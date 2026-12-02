#include <ESP8266WiFi.h>
#include <DHT.h>
#include <OneWire.h>
#include <DallasTemperature.h>

// Update these before uploading to the ESP8266.
const char * WIFI_SSID = "YOUR_WIFI_SSID";
const char * WIFI_PASSWORD = "YOUR_WIFI_PASSWORD";

const uint8_t VERSION = 0x10;
const uint8_t COMMAND_SENSOR_DATA = 0x05 | VERSION;

const uint16_t SERVER_PORT = 5000;
const uint32_t NANO_BAUD_RATE = 115200;
const size_t UART_RX_BUFFER_SIZE = 2048;
const size_t BRIDGE_BUFFER_SIZE = 512;
const uint32_t SENSOR_SEND_INTERVAL_MS = 3000;
const uint32_t CAMERA_IDLE_BEFORE_SENSOR_MS = 1000;

const uint8_t DHT_PIN = D1;
const uint8_t DHT_TYPE = DHT11;
const uint8_t ONE_WIRE_PIN = D0;

// Tune these values after testing your soil moisture sensor in dry and wet soil.
const int SOIL_MOISTURE_DRY_RAW = 850;
const int SOIL_MOISTURE_WET_RAW = 350;

WiFiServer server(SERVER_PORT);
WiFiClient activeClient;
uint8_t bridgeBuffer[BRIDGE_BUFFER_SIZE];
DHT dht(DHT_PIN, DHT_TYPE);
OneWire oneWire(ONE_WIRE_PIN);
DallasTemperature soilTemperatureSensor(&oneWire);
uint32_t lastSensorSendAt = 0;
uint32_t lastNanoActivityAt = 0;

struct SensorSnapshot {
  uint16_t moistureRaw;
  uint8_t moisturePercent;
  int16_t airTemperatureTimes10;
  uint8_t airHumidityPercent;
  int16_t soilTemperatureTimes10;
  uint8_t validityFlags;
};

enum SensorValidityFlag : uint8_t {
  SENSOR_VALID_AIR_TEMP = 0x01,
  SENSOR_VALID_AIR_HUMIDITY = 0x02,
  SENSOR_VALID_SOIL_TEMP = 0x04,
  SENSOR_VALID_SOIL_MOISTURE = 0x08
};

void connectToWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.setSleepMode(WIFI_NONE_SLEEP);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    yield();
  }
}

void setup() {
  Serial.setRxBufferSize(UART_RX_BUFFER_SIZE);
  Serial.begin(NANO_BAUD_RATE);
  Serial.setDebugOutput(false);
  dht.begin();
  soilTemperatureSensor.begin();
  connectToWifi();
  server.begin();
  server.setNoDelay(true);
}

void acceptClientIfNeeded() {
  if (activeClient && activeClient.connected()) {
    return;
  }

  if (activeClient) {
    activeClient.stop();
  }

  WiFiClient nextClient = server.available();
  if (nextClient) {
    nextClient.setNoDelay(true);
    activeClient = nextClient;
  }
}

void forwardNanoStreamToWifi() {
  if (!activeClient || !activeClient.connected()) {
    while (Serial.available() > 0) {
      Serial.read();
    }
    return;
  }

  while (Serial.available() > 0) {
    lastNanoActivityAt = millis();
    size_t availableBytes = Serial.available();
    size_t readLength = availableBytes > BRIDGE_BUFFER_SIZE ? BRIDGE_BUFFER_SIZE : availableBytes;
    size_t bytesRead = Serial.readBytes((char *) bridgeBuffer, readLength);
    size_t writeOffset = 0;

    while (writeOffset < bytesRead) {
      if (!activeClient || !activeClient.connected()) {
        return;
      }

      size_t writableBytes = activeClient.availableForWrite();
      if (writableBytes == 0) {
        delay(1);
        yield();
        continue;
      }

      size_t writeLength = bytesRead - writeOffset;
      if (writeLength > writableBytes) {
        writeLength = writableBytes;
      }

      size_t written = activeClient.write(bridgeBuffer + writeOffset, writeLength);
      if (written == 0) {
        delay(1);
        yield();
        continue;
      }

      writeOffset += written;
    }
  }
}

uint8_t sendCommandByte(uint8_t checksum, uint8_t value) {
  activeClient.write(value);
  return checksum ^ value;
}

int clampInt(int value, int minValue, int maxValue) {
  if (value < minValue) {
    return minValue;
  }
  if (value > maxValue) {
    return maxValue;
  }
  return value;
}

uint8_t calculateSoilMoisturePercent(uint16_t rawValue) {
  int mappedPercent = map(rawValue, SOIL_MOISTURE_DRY_RAW, SOIL_MOISTURE_WET_RAW, 0, 100);
  return (uint8_t) clampInt(mappedPercent, 0, 100);
}

int16_t temperatureToTimes10(float temperatureCelsius) {
  return (int16_t) (temperatureCelsius * 10.0f);
}

SensorSnapshot readSensors() {
  SensorSnapshot snapshot = {};

  snapshot.moistureRaw = (uint16_t) analogRead(A0);
  snapshot.moisturePercent = calculateSoilMoisturePercent(snapshot.moistureRaw);
  snapshot.validityFlags |= SENSOR_VALID_SOIL_MOISTURE;

  float humidity = dht.readHumidity();
  if (!isnan(humidity)) {
    snapshot.airHumidityPercent = (uint8_t) clampInt((int) humidity, 0, 100);
    snapshot.validityFlags |= SENSOR_VALID_AIR_HUMIDITY;
  }

  float airTemperature = dht.readTemperature();
  if (!isnan(airTemperature)) {
    snapshot.airTemperatureTimes10 = temperatureToTimes10(airTemperature);
    snapshot.validityFlags |= SENSOR_VALID_AIR_TEMP;
  }

  soilTemperatureSensor.requestTemperatures();
  float soilTemperature = soilTemperatureSensor.getTempCByIndex(0);
  if (soilTemperature > -127.0f && soilTemperature < 125.0f) {
    snapshot.soilTemperatureTimes10 = temperatureToTimes10(soilTemperature);
    snapshot.validityFlags |= SENSOR_VALID_SOIL_TEMP;
  }

  return snapshot;
}

void sendSensorSnapshot() {
  if (!activeClient || !activeClient.connected()) {
    return;
  }

  SensorSnapshot snapshot = readSensors();

  activeClient.write((uint8_t) 0x00);
  activeClient.write((uint8_t) 10);

  uint8_t checksum = 0;
  checksum = sendCommandByte(checksum, COMMAND_SENSOR_DATA);
  checksum = sendCommandByte(checksum, snapshot.moistureRaw & 0xFF);
  checksum = sendCommandByte(checksum, (snapshot.moistureRaw >> 8) & 0xFF);
  checksum = sendCommandByte(checksum, snapshot.moisturePercent);
  checksum = sendCommandByte(checksum, snapshot.airTemperatureTimes10 & 0xFF);
  checksum = sendCommandByte(checksum, (snapshot.airTemperatureTimes10 >> 8) & 0xFF);
  checksum = sendCommandByte(checksum, snapshot.airHumidityPercent);
  checksum = sendCommandByte(checksum, snapshot.soilTemperatureTimes10 & 0xFF);
  checksum = sendCommandByte(checksum, (snapshot.soilTemperatureTimes10 >> 8) & 0xFF);
  checksum = sendCommandByte(checksum, snapshot.validityFlags);
  activeClient.write(checksum);
}

void maybeSendSensorSnapshot() {
  uint32_t now = millis();
  if (now - lastSensorSendAt < SENSOR_SEND_INTERVAL_MS) {
    return;
  }

  if (Serial.available() > 0) {
    return;
  }

  if (now - lastNanoActivityAt < CAMERA_IDLE_BEFORE_SENSOR_MS) {
    return;
  }

  lastSensorSendAt = now;
  sendSensorSnapshot();
}

void loop() {
  acceptClientIfNeeded();
  forwardNanoStreamToWifi();
  maybeSendSensorSnapshot();
  yield();
}
