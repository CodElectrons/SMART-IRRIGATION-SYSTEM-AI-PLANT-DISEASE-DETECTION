#include <WiFi.h>
#include <ArduinoJson.h>

const char * WIFI_SSID = "DESKTOP-90RHPS7 8200";
const char * WIFI_PASSWORD = "65d1?99C";

const uint16_t SERVER_PORT = 6000;

const uint8_t PUMP_RELAY_PIN = 15;
const uint8_t HEATER_RELAY_PIN = 4;
const uint8_t COOLER_RELAY_PIN = 2;

// Many relay modules are active LOW. Change to HIGH if your module is active HIGH.
const bool RELAY_ACTIVE_LEVEL = LOW;
const bool RELAY_INACTIVE_LEVEL = HIGH;

WiFiServer server(SERVER_PORT);
WiFiClient activeClient;
String incomingLine;

bool pumpOn = false;
bool heaterOn = false;
bool coolerOn = false;
bool automationEnabled = false;

void setRelayPin(uint8_t pin, bool enabled) {
  digitalWrite(pin, enabled ? RELAY_ACTIVE_LEVEL : RELAY_INACTIVE_LEVEL);
}

void applyRelayStates() {
  setRelayPin(PUMP_RELAY_PIN, pumpOn);
  setRelayPin(HEATER_RELAY_PIN, heaterOn);
  setRelayPin(COOLER_RELAY_PIN, coolerOn);
}

void connectToWifi() {
  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
  }
}

void sendStatus(const char * message) {
  if (!activeClient || !activeClient.connected()) {
    return;
  }

  StaticJsonDocument<256> doc;
  doc["type"] = "status";
  doc["connected"] = true;
  doc["pump_on"] = pumpOn;
  doc["heater_on"] = heaterOn;
  doc["cooler_on"] = coolerOn;
  doc["automation_enabled"] = automationEnabled;
  doc["message"] = message;

  serializeJson(doc, activeClient);
  activeClient.println();
}

void handleSetCommand(JsonDocument & doc) {
  pumpOn = doc["pump_on"] | false;
  heaterOn = doc["heater_on"] | false;
  coolerOn = doc["cooler_on"] | false;
  automationEnabled = doc["automation_enabled"] | false;

  // Safety: heater and cooler should not be on together.
  if (heaterOn && coolerOn) {
    coolerOn = false;
  }

  applyRelayStates();
  sendStatus(doc["reason"] | "set");
}

void processIncomingLine(const String & line) {
  StaticJsonDocument<256> doc;
  DeserializationError error = deserializeJson(doc, line);
  if (error) {
    sendStatus("json_error");
    return;
  }

  const char * type = doc["type"] | "";
  if (strcmp(type, "set") == 0) {
    handleSetCommand(doc);
  } else if (strcmp(type, "ping") == 0) {
    sendStatus("pong");
  } else {
    sendStatus("unknown_command");
  }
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
    incomingLine = "";
    sendStatus("connected");
  }
}

void readClientCommands() {
  if (!activeClient || !activeClient.connected()) {
    return;
  }

  while (activeClient.available() > 0) {
    char value = (char) activeClient.read();
    if (value == '\n') {
      String line = incomingLine;
      incomingLine = "";
      line.trim();
      if (line.length() > 0) {
        processIncomingLine(line);
      }
    } else if (value != '\r') {
      incomingLine += value;
    }
  }
}

void setup() {
  pinMode(PUMP_RELAY_PIN, OUTPUT);
  pinMode(HEATER_RELAY_PIN, OUTPUT);
  pinMode(COOLER_RELAY_PIN, OUTPUT);
  applyRelayStates();

  Serial.begin(115200);
  connectToWifi();
  server.begin();
}

void loop() {
  acceptClientIfNeeded();
  readClientCommands();
  delay(5);
}
