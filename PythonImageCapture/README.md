# PythonImageCapture

Python desktop alternative to the Java `ArduImageCapture` tool.

Features:
- Live OV7670 frame viewer
- `Serial` and `WiFi` input modes
- Save captured frames as PNG
- Debug log panel
- PlantNet disease/plant identification panel using an API key

## Install

```powershell
cd "d:\Engineering\University\S1\2nd term\Optical Communications Systems\Проект\SANDBOX\camera\PythonImageCapture"
python -m venv .venv
.venv\Scripts\Activate.ps1
pip install -r requirements.txt
```

## Run

```powershell
python app.py
```

## Notes

- For `WiFi` mode, use the ESP8266 IP address and port `5000`.
- For `Serial` mode, select the COM port used by the Arduino Nano.
- Add your PlantNet API key in the app UI or set `PLANTNET_API_KEY` in your environment.
- The default PlantNet project is `diseases`; use a normal PlantNet project such as `all` for plant identification instead.
- The default organ is `leaf`.
