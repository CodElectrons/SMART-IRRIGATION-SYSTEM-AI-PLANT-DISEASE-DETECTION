import json
import os
import queue
import socket
import threading
from dataclasses import dataclass
from datetime import datetime
from io import BytesIO
from pathlib import Path
from typing import Callable, List, Optional, Tuple

import tkinter as tk
from tkinter import filedialog, messagebox, ttk

import requests
import serial
import serial.tools.list_ports
from PIL import Image, ImageTk


APP_DIR = Path(__file__).resolve().parent
ROOT_DIR = APP_DIR.parent
SETTINGS_FILE = APP_DIR / "settings.json"

MAX_W = 640
MAX_H = 480
UI_POLL_INTERVAL_MS = 20

SUPPORTED_COMMAND_VERSION = 0x10
COMMAND_MASK = 0x0F
COMMAND_NEW_FRAME = 0x01
COMMAND_DEBUG_DATA = 0x03
COMMAND_SENSOR_DATA = 0x05

H_BYTE_PARITY_CHECK = 0b00100000
H_BYTE_PARITY_INVERT = 0b00001000
L_BYTE_PARITY_CHECK = 0b00001000
L_BYTE_PARITY_INVERT = 0b00100000


@dataclass
class Settings:
    connection_mode: str = "WiFi"
    wifi_host: str = "192.168.1.50"
    wifi_port: int = 5000
    serial_port: str = ""
    baud_rate: int = 115200
    save_folder: str = ""
    plantnet_api_key: str = ""
    plantnet_project: str = "diseases"
    plantnet_organs: str = "leaf"
    controller_host: str = "192.168.137.50"
    controller_port: int = 6000
    moisture_threshold_percent: int = 35
    heater_on_below_c: float = 18.0
    cooler_on_above_c: float = 30.0
    automation_enabled: bool = True


@dataclass
class SensorData:
    moisture_raw: Optional[int] = None
    moisture_percent: Optional[int] = None
    air_temperature_c: Optional[float] = None
    air_humidity_percent: Optional[int] = None
    soil_temperature_c: Optional[float] = None


@dataclass
class RelayStatus:
    connected: bool = False
    pump_on: bool = False
    heater_on: bool = False
    cooler_on: bool = False
    automation_enabled: bool = False
    message: str = "Disconnected"


class FrameDecoder:
    def __init__(self, on_frame, on_debug, on_sensor):
        self.on_frame = on_frame
        self.on_debug = on_debug
        self.on_sensor = on_sensor
        self.reset_frame(640, 480, "rgb565_parity")
        self.active_command = None
        self.command_length = -1
        self.command_bytes = bytearray()
        self.pixel_bytes = bytearray()

    def reset_frame(self, width: int, height: int, pixel_format: str):
        self.width = max(1, min(MAX_W, width))
        self.height = max(1, min(MAX_H, height))
        self.pixel_format = pixel_format
        self.image = Image.new("RGB", (self.width, self.height), "black")
        self.pixels = self.image.load()
        self.x = 0
        self.y = 0

    def add_bytes(self, data: bytes):
        for value in data:
            self.add_byte(value)

    def add_byte(self, value: int):
        if self.active_command is None:
            if value == 0:
                self.active_command = True
                self.command_length = -1
                self.command_bytes = bytearray()
                self.pixel_bytes = bytearray()
            else:
                self.process_pixel_byte(value)
        else:
            if self.command_length < 0:
                self.command_length = value
            else:
                self.command_bytes.append(value)
                if len(self.command_bytes) >= self.command_length + 1:
                    self.process_command(bytes(self.command_bytes))
                    self.active_command = None

    def process_command(self, command_data: bytes):
        checksum = 0
        for value in command_data[:-1]:
            checksum ^= value
        if checksum != command_data[-1]:
            self.on_debug("Command checksum failed")
            return

        command_byte = command_data[0]
        command_code = command_byte & COMMAND_MASK
        command_version = command_byte & ~COMMAND_MASK
        if command_version != SUPPORTED_COMMAND_VERSION:
            self.on_debug(f"Unsupported command version 0x{command_version:02X}")
            return

        if command_code == COMMAND_NEW_FRAME:
            self.process_new_frame(command_data)
        elif command_code == COMMAND_DEBUG_DATA:
            self.process_debug_data(command_data)
        elif command_code == COMMAND_SENSOR_DATA:
            self.process_sensor_data(command_data)
        else:
            self.on_debug(f"Unknown command code {command_code}")

    def process_new_frame(self, command_data: bytes):
        if len(command_data) < 5:
            return
        width = (command_data[1] & 0xFF) | ((command_data[3] & 0x03) << 8)
        height = (command_data[2] & 0xFF) | ((command_data[3] & 0x0C) << 6)
        pixel_format_code = (command_data[3] & 0xF0) >> 4
        pixel_format = {
            1: "rgb565_parity",
            2: "grayscale_parity",
        }.get(pixel_format_code, "rgb565_parity")
        self.reset_frame(width, height, pixel_format)

    def process_debug_data(self, command_data: bytes):
        text = bytes(command_data[1:-1]).decode("utf-8", errors="replace")
        self.on_debug(text)

    def process_sensor_data(self, command_data: bytes):
        if len(command_data) < 10:
            self.on_debug("Invalid sensor packet length")
            return

        moisture_raw = command_data[1] | (command_data[2] << 8)
        moisture_percent = command_data[3]
        air_temperature_times10 = self.to_signed_16(command_data[4] | (command_data[5] << 8))
        air_humidity_percent = command_data[6]
        soil_temperature_times10 = self.to_signed_16(command_data[7] | (command_data[8] << 8))
        validity_flags = command_data[9]

        sensor_data = SensorData(
            moisture_raw=moisture_raw if validity_flags & 0x08 else None,
            moisture_percent=moisture_percent if validity_flags & 0x08 else None,
            air_temperature_c=(air_temperature_times10 / 10.0) if validity_flags & 0x01 else None,
            air_humidity_percent=air_humidity_percent if validity_flags & 0x02 else None,
            soil_temperature_c=(soil_temperature_times10 / 10.0) if validity_flags & 0x04 else None,
        )
        self.on_sensor(sensor_data)

    def process_pixel_byte(self, value: int):
        self.pixel_bytes.append(value)
        required = 2 if self.pixel_format in ("rgb565_parity", "grayscale_parity") else 1
        while len(self.pixel_bytes) >= required:
            if self.pixel_format == "rgb565_parity":
                pixel = self.read_rgb565_parity()
                if pixel is None:
                    break
                self.write_pixel(pixel)
            elif self.pixel_format == "grayscale_parity":
                pixels = self.read_grayscale_parity()
                if pixels is None:
                    break
                for pixel in pixels:
                    self.write_pixel(pixel)
            else:
                self.pixel_bytes.clear()
                break

    def read_rgb565_parity(self) -> Optional[Tuple[int, int, int]]:
        if len(self.pixel_bytes) < 2:
            return None
        h = self.pixel_bytes[0]
        l = self.pixel_bytes[1]
        first_is_high = ((h & H_BYTE_PARITY_CHECK) > 0) != ((h & H_BYTE_PARITY_INVERT) > 0)
        second_is_low = ((l & L_BYTE_PARITY_CHECK) > 0) == ((l & L_BYTE_PARITY_INVERT) > 0)
        if not first_is_high and not second_is_low:
            del self.pixel_bytes[0]
            return None

        if first_is_high and second_is_low:
            del self.pixel_bytes[:2]
            return self.rgb565_to_rgb(h, l)

        if not first_is_high:
            fixed = self.rgb565_to_rgb(0, h)
            del self.pixel_bytes[0]
            return fixed

        fixed = self.rgb565_to_rgb(h, 0)
        del self.pixel_bytes[0]
        return fixed

    def read_grayscale_parity(self) -> Optional[List[Tuple[int, int, int]]]:
        if len(self.pixel_bytes) < 2:
            return None
        first = self.pixel_bytes[0]
        second = self.pixel_bytes[1]
        del self.pixel_bytes[:2]

        result = []
        if (first & 1) == 0:
            result.append((first, first, first))
        else:
            result.append((0, 0, 0))
            result.append((first, first, first))
            self.pixel_bytes.insert(0, second)
            return result

        if (second & 1) == 1:
            result.append((second, second, second))
        else:
            result.append((0, 0, 0))
            self.pixel_bytes.insert(0, second)
        return result

    def rgb565_to_rgb(self, high: int, low: int) -> Tuple[int, int, int]:
        raw = ((high & 0xFF) << 8) | (low & 0xFF)
        r = (raw >> 8) & 0xF8
        g = (raw >> 3) & 0xFC
        b = (raw << 3) & 0xF8
        return r, g, b

    def to_signed_16(self, value: int) -> int:
        return value - 0x10000 if value & 0x8000 else value

    def write_pixel(self, pixel: Tuple[int, int, int]):
        if self.y >= self.height:
            return
        self.pixels[self.x, self.y] = pixel
        self.x += 1
        if self.x >= self.width:
            self.x = 0
            self.y += 1
            if self.y >= self.height:
                self.on_frame(self.image.copy())


class StreamReader:
    def __init__(self, on_bytes, on_status):
        self.on_bytes = on_bytes
        self.on_status = on_status
        self.thread = None
        self.stop_event = threading.Event()
        self.connection = None

    def start_serial(self, port: str, baud_rate: int):
        self.stop()
        self.stop_event.clear()
        self.connection = serial.Serial(port=port, baudrate=baud_rate, timeout=1)
        self.thread = threading.Thread(target=self._serial_loop, daemon=True)
        self.thread.start()
        self.on_status(f"Connected to serial {port} @ {baud_rate}")

    def start_tcp(self, host: str, port: int):
        self.stop()
        self.stop_event.clear()
        sock = socket.create_connection((host, port), timeout=5)
        sock.settimeout(1.0)
        self.connection = sock
        self.thread = threading.Thread(target=self._tcp_loop, daemon=True)
        self.thread.start()
        self.on_status(f"Connected to WiFi {host}:{port}")

    def _serial_loop(self):
        try:
            while not self.stop_event.is_set():
                data = self.connection.read(4096)
                if data:
                    self.on_bytes(data)
        except Exception as exc:
            self.on_status(f"Serial error: {exc}")

    def _tcp_loop(self):
        try:
            while not self.stop_event.is_set():
                try:
                    data = self.connection.recv(4096)
                except socket.timeout:
                    continue
                if not data:
                    break
                self.on_bytes(data)
        except Exception as exc:
            self.on_status(f"WiFi error: {exc}")
        finally:
            self.on_status("WiFi connection closed")

    def stop(self):
        self.stop_event.set()
        if self.connection is not None:
            try:
                self.connection.close()
            except Exception:
                pass
            self.connection = None

    def is_running(self) -> bool:
        return self.connection is not None


class RelayControllerClient:
    def __init__(self, on_message: Callable[[dict], None], on_status: Callable[[str], None]):
        self.on_message = on_message
        self.on_status = on_status
        self.socket = None
        self.thread = None
        self.stop_event = threading.Event()
        self.send_lock = threading.Lock()

    def connect(self, host: str, port: int):
        self.disconnect()
        self.stop_event.clear()
        sock = socket.create_connection((host, port), timeout=5)
        sock.settimeout(1.0)
        self.socket = sock
        self.thread = threading.Thread(target=self._recv_loop, daemon=True)
        self.thread.start()
        self.on_status(f"Connected to relay controller {host}:{port}")

    def _recv_loop(self):
        buffer = ""
        try:
            while not self.stop_event.is_set():
                try:
                    data = self.socket.recv(1024)
                except socket.timeout:
                    continue
                if not data:
                    break
                buffer += data.decode("utf-8", errors="replace")
                while "\n" in buffer:
                    line, buffer = buffer.split("\n", 1)
                    line = line.strip()
                    if not line:
                        continue
                    try:
                        payload = json.loads(line)
                        self.on_message(payload)
                    except Exception as exc:
                        self.on_status(f"Relay controller JSON error: {exc}")
        except Exception as exc:
            self.on_status(f"Relay controller error: {exc}")
        finally:
            self.disconnect(notify=False)
            self.on_message({"type": "status", "connected": False, "message": "Disconnected"})

    def send(self, payload: dict):
        if self.socket is None:
            return
        message = json.dumps(payload) + "\n"
        with self.send_lock:
            self.socket.sendall(message.encode("utf-8"))

    def disconnect(self, notify: bool = True):
        self.stop_event.set()
        if self.socket is not None:
            try:
                self.socket.close()
            except Exception:
                pass
            self.socket = None
        if notify:
            self.on_status("Relay controller disconnected")

    def is_connected(self) -> bool:
        return self.socket is not None


class AiRunner:
    def __init__(self, root: tk.Tk, on_result, on_error):
        self.root = root
        self.on_result = on_result
        self.on_error = on_error
        self.busy = False
        self.settings_provider = None

    def configure(self, settings_provider):
        self.settings_provider = settings_provider

    def get_api_key(self) -> str:
        env_key = os.environ.get("PLANTNET_API_KEY", "").strip()
        if env_key:
            return env_key
        if self.settings_provider is None:
            return ""
        return self.settings_provider().plantnet_api_key.strip()

    def available(self) -> bool:
        return bool(self.get_api_key())

    def analyze(self, image: Image.Image):
        if self.busy or not self.available():
            return
        self.busy = True

        def worker():
            try:
                result = self.call_plantnet(image)
                self.root.after(0, lambda: self.on_result(result))
            except Exception as exc:
                self.root.after(0, lambda: self.on_error(str(exc)))
            finally:
                self.busy = False

        threading.Thread(target=worker, daemon=True).start()

    def call_plantnet(self, image: Image.Image) -> dict:
        if self.settings_provider is None:
            raise RuntimeError("AI settings are not available")

        settings = self.settings_provider()
        api_key = self.get_api_key()
        project = (settings.plantnet_project or "all").strip()
        organs = [organ.strip() for organ in (settings.plantnet_organs or "leaf").split(",") if organ.strip()]
        if project.lower() in {"disease", "diseases"}:
            endpoint = f"https://my-api.plantnet.org/v2/diseases/identify?api-key={api_key}"
        else:
            endpoint = f"https://my-api.plantnet.org/v2/identify/{project}?api-key={api_key}"

        image_buffer = BytesIO()
        image.save(image_buffer, format="JPEG", quality=90)
        image_buffer.seek(0)

        files = [
            ("images", ("frame.jpg", image_buffer, "image/jpeg"))
        ]
        data = {
            "organs": organs
        }

        response = requests.post(endpoint, files=files, data=data, timeout=30)
        response.raise_for_status()
        payload = response.json()
        return self.parse_payload(payload)

    def parse_payload(self, payload: dict) -> dict:
        results = payload.get("results", [])
        if not results:
            return {
                "label": "No result",
                "confidence": "0.00%",
                "top": json.dumps(payload, indent=2)
            }

        top_lines = []
        for item in results[:3]:
            item_label = self.result_label(item)
            item_score = float(item.get("score", 0.0)) * 100.0
            top_lines.append(f"{item_label}: {item_score:.2f}%")

        best = results[0]
        label = self.result_label(best)
        confidence = float(best.get("score", 0.0)) * 100.0
        return {
            "label": label,
            "confidence": f"{confidence:.2f}%",
            "top": "\n".join(top_lines)
        }

    def result_label(self, item: dict) -> str:
        species = item.get("species")
        if isinstance(species, dict):
            label = species.get("scientificNameWithoutAuthor") or species.get("scientificName")
            common_names = species.get("commonNames", [])
            if label and common_names:
                return f"{label} ({common_names[0]})"
            if label:
                return label

        disease = item.get("disease") or item.get("pathogen") or item.get("diagnosis")
        if isinstance(disease, dict):
            label = (
                disease.get("name")
                or disease.get("scientificNameWithoutAuthor")
                or disease.get("scientificName")
                or disease.get("label")
            )
            common_names = disease.get("commonNames", [])
            if label and common_names:
                return f"{label} ({common_names[0]})"
            if label:
                return label
        if isinstance(disease, str) and disease:
            return disease

        for key in ("name", "label", "scientificNameWithoutAuthor", "scientificName"):
            value = item.get(key)
            if isinstance(value, str) and value:
                return value
        return "Unknown"


class App:
    def __init__(self):
        self.root = tk.Tk()
        self.root.title("PythonImageCapture")
        self.settings = self.load_settings()
        self.events = queue.Queue()
        self.current_image = Image.new("RGB", (320, 240), "black")
        self.current_sensor_data = SensorData()
        self.current_relay_status = RelayStatus()
        self.last_ai_result = None
        self.tk_image = None
        self.reader = StreamReader(self.on_stream_bytes, self.queue_debug)
        self.relay_controller = RelayControllerClient(self.on_relay_controller_message, self.queue_debug)
        self.decoder = FrameDecoder(self.on_frame_captured, self.queue_debug, self.on_sensor_data_received)
        self.ai_runner = AiRunner(self.root, self.show_ai_result, self.show_ai_error)
        self.ai_runner.configure(lambda: self.settings)
        self.save_folder = Path(self.settings.save_folder) if self.settings.save_folder else None
        self.build_ui()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(UI_POLL_INTERVAL_MS, self.process_events)

    def load_settings(self) -> Settings:
        if SETTINGS_FILE.is_file():
            try:
                data = json.loads(SETTINGS_FILE.read_text(encoding="utf-8"))
                return Settings(**data)
            except Exception:
                pass
        return Settings()

    def save_settings(self):
        data = Settings(
            connection_mode=self.connection_mode.get(),
            wifi_host=self.wifi_host.get(),
            wifi_port=int(self.wifi_port.get() or "5000"),
            serial_port=self.serial_port.get(),
            baud_rate=int(self.baud_rate.get() or "115200"),
            save_folder=str(self.save_folder) if self.save_folder else "",
            plantnet_api_key=self.plantnet_api_key.get(),
            plantnet_project=self.plantnet_project.get(),
            plantnet_organs=self.plantnet_organs.get(),
            controller_host=self.controller_host.get(),
            controller_port=int(self.controller_port.get() or "6000"),
            moisture_threshold_percent=int(self.moisture_threshold_percent.get() or "35"),
            heater_on_below_c=float(self.heater_on_below_c.get() or "18.0"),
            cooler_on_above_c=float(self.cooler_on_above_c.get() or "30.0"),
            automation_enabled=bool(self.automation_enabled.get()),
        )
        self.settings = data
        SETTINGS_FILE.write_text(json.dumps(data.__dict__, indent=2), encoding="utf-8")

    def build_ui(self):
        top = ttk.Frame(self.root, padding=8)
        top.pack(fill="x")

        self.connection_mode = tk.StringVar(value=self.settings.connection_mode)
        ttk.Label(top, text="Mode").grid(row=0, column=0, sticky="w")
        ttk.Combobox(top, textvariable=self.connection_mode, values=["WiFi", "Serial"], width=10, state="readonly").grid(row=0, column=1, padx=4)

        self.serial_port = tk.StringVar(value=self.settings.serial_port)
        ttk.Label(top, text="COM").grid(row=0, column=2, sticky="w")
        self.combobox_port = ttk.Combobox(top, textvariable=self.serial_port, values=self.get_serial_ports(), width=12)
        self.combobox_port.grid(row=0, column=3, padx=4)

        self.baud_rate = tk.StringVar(value=str(self.settings.baud_rate))
        ttk.Label(top, text="Baud").grid(row=0, column=4, sticky="w")
        ttk.Combobox(top, textvariable=self.baud_rate, values=["115200", "500000", "1000000"], width=10).grid(row=0, column=5, padx=4)

        self.wifi_host = tk.StringVar(value=self.settings.wifi_host)
        ttk.Label(top, text="Host").grid(row=0, column=6, sticky="w")
        ttk.Entry(top, textvariable=self.wifi_host, width=16).grid(row=0, column=7, padx=4)

        self.wifi_port = tk.StringVar(value=str(self.settings.wifi_port))
        ttk.Label(top, text="Port").grid(row=0, column=8, sticky="w")
        ttk.Entry(top, textvariable=self.wifi_port, width=8).grid(row=0, column=9, padx=4)

        ttk.Button(top, text="Refresh Ports", command=self.refresh_ports).grid(row=0, column=10, padx=4)
        ttk.Button(top, text="Listen", command=self.start_stream).grid(row=0, column=11, padx=4)
        ttk.Button(top, text="Stop", command=self.stop_stream).grid(row=0, column=12, padx=4)

        ai_top = ttk.Frame(self.root, padding=(8, 0, 8, 8))
        ai_top.pack(fill="x")
        self.plantnet_api_key = tk.StringVar(value=self.settings.plantnet_api_key)
        self.plantnet_project = tk.StringVar(value=self.settings.plantnet_project)
        self.plantnet_organs = tk.StringVar(value=self.settings.plantnet_organs)
        ttk.Label(ai_top, text="PlantNet Key").grid(row=0, column=0, sticky="w")
        ttk.Entry(ai_top, textvariable=self.plantnet_api_key, width=28, show="*").grid(row=0, column=1, padx=4)
        ttk.Label(ai_top, text="Project").grid(row=0, column=2, sticky="w")
        ttk.Entry(ai_top, textvariable=self.plantnet_project, width=10).grid(row=0, column=3, padx=4)
        ttk.Label(ai_top, text="Organs").grid(row=0, column=4, sticky="w")
        ttk.Entry(ai_top, textvariable=self.plantnet_organs, width=16).grid(row=0, column=5, padx=4)
        ttk.Button(ai_top, text="Save AI Settings", command=self.save_settings).grid(row=0, column=6, padx=4)

        relay_top = ttk.Frame(self.root, padding=(8, 0, 8, 8))
        relay_top.pack(fill="x")
        self.controller_host = tk.StringVar(value=self.settings.controller_host)
        self.controller_port = tk.StringVar(value=str(self.settings.controller_port))
        self.moisture_threshold_percent = tk.StringVar(value=str(self.settings.moisture_threshold_percent))
        self.heater_on_below_c = tk.StringVar(value=str(self.settings.heater_on_below_c))
        self.cooler_on_above_c = tk.StringVar(value=str(self.settings.cooler_on_above_c))
        self.automation_enabled = tk.BooleanVar(value=self.settings.automation_enabled)
        ttk.Label(relay_top, text="Relay Host").grid(row=0, column=0, sticky="w")
        ttk.Entry(relay_top, textvariable=self.controller_host, width=16).grid(row=0, column=1, padx=4)
        ttk.Label(relay_top, text="Port").grid(row=0, column=2, sticky="w")
        ttk.Entry(relay_top, textvariable=self.controller_port, width=7).grid(row=0, column=3, padx=4)
        ttk.Label(relay_top, text="Moisture <=").grid(row=0, column=4, sticky="w")
        ttk.Entry(relay_top, textvariable=self.moisture_threshold_percent, width=6).grid(row=0, column=5, padx=4)
        ttk.Label(relay_top, text="Heater <").grid(row=0, column=6, sticky="w")
        ttk.Entry(relay_top, textvariable=self.heater_on_below_c, width=6).grid(row=0, column=7, padx=4)
        ttk.Label(relay_top, text="Cooler >").grid(row=0, column=8, sticky="w")
        ttk.Entry(relay_top, textvariable=self.cooler_on_above_c, width=6).grid(row=0, column=9, padx=4)
        ttk.Checkbutton(relay_top, text="Automation", variable=self.automation_enabled, command=self.on_automation_changed).grid(row=0, column=10, padx=4)
        ttk.Button(relay_top, text="Connect Relays", command=self.connect_relay_controller).grid(row=0, column=11, padx=4)
        ttk.Button(relay_top, text="Save Relay Settings", command=self.save_settings).grid(row=0, column=12, padx=4)

        center = ttk.Frame(self.root, padding=(8, 0, 8, 8))
        center.pack(fill="both", expand=True)

        left = ttk.Frame(center)
        left.pack(side="left", fill="both", expand=True)

        self.image_label = ttk.Label(left)
        self.image_label.pack(fill="both", expand=True)

        save_bar = ttk.Frame(left)
        save_bar.pack(fill="x", pady=(8, 0))
        ttk.Button(save_bar, text="Select Save Folder", command=self.select_save_folder).pack(side="left")
        self.save_label = ttk.Label(save_bar, text=str(self.save_folder) if self.save_folder else "No save folder selected")
        self.save_label.pack(side="left", padx=8)

        right = ttk.Frame(center)
        right.pack(side="left", fill="both", expand=True, padx=(8, 0))

        sensor_panel = ttk.LabelFrame(right, text="Sensors")
        sensor_panel.pack(fill="x", pady=(0, 8))
        self.soil_moisture_value = ttk.Label(sensor_panel, text="Soil Moisture: N/A")
        self.soil_moisture_value.pack(anchor="w", padx=8, pady=(6, 0))
        self.soil_moisture_raw_value = ttk.Label(sensor_panel, text="Soil Moisture Raw: N/A")
        self.soil_moisture_raw_value.pack(anchor="w", padx=8)
        self.air_temperature_value = ttk.Label(sensor_panel, text="Air Temperature: N/A")
        self.air_temperature_value.pack(anchor="w", padx=8)
        self.air_humidity_value = ttk.Label(sensor_panel, text="Air Humidity: N/A")
        self.air_humidity_value.pack(anchor="w", padx=8)
        self.soil_temperature_value = ttk.Label(sensor_panel, text="Soil Temperature: N/A")
        self.soil_temperature_value.pack(anchor="w", padx=8, pady=(0, 6))

        relay_panel = ttk.LabelFrame(right, text="Relay Status")
        relay_panel.pack(fill="x", pady=(0, 8))
        self.relay_connection_value = ttk.Label(relay_panel, text="Controller: Disconnected")
        self.relay_connection_value.pack(anchor="w", padx=8, pady=(6, 0))
        self.pump_status_value = ttk.Label(relay_panel, text="Pump: OFF")
        self.pump_status_value.pack(anchor="w", padx=8)
        self.heater_status_value = ttk.Label(relay_panel, text="Heater: OFF")
        self.heater_status_value.pack(anchor="w", padx=8)
        self.cooler_status_value = ttk.Label(relay_panel, text="Cooler: OFF")
        self.cooler_status_value.pack(anchor="w", padx=8)
        self.automation_status_value = ttk.Label(relay_panel, text="Automation: OFF")
        self.automation_status_value.pack(anchor="w", padx=8, pady=(0, 6))

        ttk.Label(right, text="Debug").pack(anchor="w")
        self.debug_text = tk.Text(right, height=16, width=55)
        self.debug_text.pack(fill="both", expand=True)

        ttk.Label(right, text="AI Result").pack(anchor="w", pady=(8, 0))
        self.ai_status = ttk.Label(right, text="PlantNet ready" if self.ai_runner.available() else "PlantNet API key not set")
        self.ai_status.pack(anchor="w")
        self.ai_text = tk.Text(right, height=10, width=55)
        self.ai_text.pack(fill="both", expand=True)

        self.render_image(self.current_image)
        self.render_relay_status()

    def get_serial_ports(self) -> List[str]:
        return [port.device for port in serial.tools.list_ports.comports()]

    def refresh_ports(self):
        self.combobox_port["values"] = self.get_serial_ports()

    def select_save_folder(self):
        selected = filedialog.askdirectory()
        if selected:
            self.save_folder = Path(selected)
            self.save_label.config(text=selected)
            self.save_settings()

    def start_stream(self):
        try:
            if self.connection_mode.get() == "Serial":
                self.reader.start_serial(self.serial_port.get(), int(self.baud_rate.get()))
            else:
                self.reader.start_tcp(self.wifi_host.get(), int(self.wifi_port.get()))
            self.save_settings()
        except Exception as exc:
            messagebox.showerror("Connection Error", str(exc))

    def stop_stream(self):
        self.reader.stop()
        self.queue_debug("Connection stopped")

    def on_stream_bytes(self, data: bytes):
        self.decoder.add_bytes(data)

    def on_frame_captured(self, image: Image.Image):
        self.events.put(("frame", image))

    def on_sensor_data_received(self, sensor_data: SensorData):
        self.events.put(("sensor", sensor_data))

    def on_relay_controller_message(self, payload: dict):
        self.events.put(("relay", payload))

    def queue_debug(self, text: str):
        self.events.put(("debug", text))

    def process_events(self):
        latest_frame = None
        latest_sensor = None
        latest_relay_payload = None
        debug_messages = []

        while True:
            try:
                event_type, payload = self.events.get_nowait()
            except queue.Empty:
                break
            if event_type == "frame":
                latest_frame = payload
            elif event_type == "sensor":
                latest_sensor = payload
            elif event_type == "relay":
                latest_relay_payload = payload
            elif event_type == "debug":
                debug_messages.append(payload)

        if latest_frame is not None:
            self.current_image = latest_frame
            self.render_image(latest_frame)
            self.maybe_save_image(latest_frame)
            self.ai_status.config(text="PlantNet analyzing..." if self.ai_runner.available() else "PlantNet API key not set")
            self.ai_runner.analyze(latest_frame)

        if latest_sensor is not None:
            self.current_sensor_data = latest_sensor
            self.render_sensor_data(latest_sensor)
            self.apply_automation(latest_sensor)

        if latest_relay_payload is not None:
            self.update_relay_status_from_payload(latest_relay_payload)
            self.render_relay_status()

        if debug_messages:
            self.debug_text.insert("end", "\n".join(debug_messages) + "\n")
            self.debug_text.see("end")

        self.root.after(UI_POLL_INTERVAL_MS, self.process_events)

    def render_image(self, image: Image.Image):
        display = image.copy()
        display.thumbnail((640, 480))
        self.tk_image = ImageTk.PhotoImage(display)
        self.image_label.config(image=self.tk_image)

    def maybe_save_image(self, image: Image.Image):
        if not self.save_folder:
            return
        self.save_folder.mkdir(parents=True, exist_ok=True)
        filename = datetime.now().strftime("%Y-%m-%d_%H.%M.%S.%f")[:-3] + ".png"
        image.save(self.save_folder / filename)

    def render_sensor_data(self, sensor_data: SensorData):
        soil_moisture_text = "N/A" if sensor_data.moisture_percent is None else f"{sensor_data.moisture_percent}%"
        soil_moisture_raw_text = "N/A" if sensor_data.moisture_raw is None else str(sensor_data.moisture_raw)
        air_temperature_text = "N/A" if sensor_data.air_temperature_c is None else f"{sensor_data.air_temperature_c:.1f} C"
        air_humidity_text = "N/A" if sensor_data.air_humidity_percent is None else f"{sensor_data.air_humidity_percent}%"
        soil_temperature_text = "N/A" if sensor_data.soil_temperature_c is None else f"{sensor_data.soil_temperature_c:.1f} C"

        self.soil_moisture_value.config(text=f"Soil Moisture: {soil_moisture_text}")
        self.soil_moisture_raw_value.config(text=f"Soil Moisture Raw: {soil_moisture_raw_text}")
        self.air_temperature_value.config(text=f"Air Temperature: {air_temperature_text}")
        self.air_humidity_value.config(text=f"Air Humidity: {air_humidity_text}")
        self.soil_temperature_value.config(text=f"Soil Temperature: {soil_temperature_text}")

    def render_relay_status(self):
        self.relay_connection_value.config(text=f"Controller: {'Connected' if self.current_relay_status.connected else 'Disconnected'}")
        self.pump_status_value.config(text=f"Pump: {'ON' if self.current_relay_status.pump_on else 'OFF'}")
        self.heater_status_value.config(text=f"Heater: {'ON' if self.current_relay_status.heater_on else 'OFF'}")
        self.cooler_status_value.config(text=f"Cooler: {'ON' if self.current_relay_status.cooler_on else 'OFF'}")
        self.automation_status_value.config(text=f"Automation: {'ON' if self.current_relay_status.automation_enabled else 'OFF'}")

    def connect_relay_controller(self):
        try:
            self.save_settings()
            self.relay_controller.connect(self.controller_host.get(), int(self.controller_port.get()))
            self.send_automation_state()
        except Exception as exc:
            messagebox.showerror("Relay Connection Error", str(exc))

    def on_automation_changed(self):
        self.save_settings()
        self.send_automation_state()

    def send_automation_state(self):
        if not self.relay_controller.is_connected():
            return
        desired = self.compute_desired_relay_state(self.current_sensor_data)
        desired["type"] = "set"
        desired["automation_enabled"] = bool(self.automation_enabled.get())
        desired["reason"] = "automation_update"
        self.relay_controller.send(desired)

    def apply_automation(self, sensor_data: SensorData):
        if not self.relay_controller.is_connected():
            return
        desired = self.compute_desired_relay_state(sensor_data)
        desired["type"] = "set"
        desired["automation_enabled"] = bool(self.automation_enabled.get())
        desired["reason"] = "sensor_update"
        self.relay_controller.send(desired)

    def compute_desired_relay_state(self, sensor_data: SensorData) -> dict:
        automation_enabled = bool(self.automation_enabled.get())
        pump_on = False
        heater_on = False
        cooler_on = False

        if automation_enabled:
            if sensor_data.moisture_percent is not None:
                pump_on = sensor_data.moisture_percent <= int(self.moisture_threshold_percent.get() or "35")

            temperature = sensor_data.air_temperature_c
            if temperature is not None:
                if temperature < float(self.heater_on_below_c.get() or "18.0"):
                    heater_on = True
                    cooler_on = False
                elif temperature > float(self.cooler_on_above_c.get() or "30.0"):
                    cooler_on = True
                    heater_on = False

        return {
            "pump_on": pump_on,
            "heater_on": heater_on,
            "cooler_on": cooler_on,
        }

    def update_relay_status_from_payload(self, payload: dict):
        if payload.get("type") != "status":
            return
        self.current_relay_status.connected = bool(payload.get("connected", self.current_relay_status.connected))
        self.current_relay_status.pump_on = bool(payload.get("pump_on", self.current_relay_status.pump_on))
        self.current_relay_status.heater_on = bool(payload.get("heater_on", self.current_relay_status.heater_on))
        self.current_relay_status.cooler_on = bool(payload.get("cooler_on", self.current_relay_status.cooler_on))
        self.current_relay_status.automation_enabled = bool(payload.get("automation_enabled", self.current_relay_status.automation_enabled))
        self.current_relay_status.message = str(payload.get("message", self.current_relay_status.message))

    def show_ai_result(self, result: dict):
        self.last_ai_result = result
        self.ai_status.config(text=f"{result['label']} ({result['confidence']})")
        self.ai_text.delete("1.0", "end")
        self.ai_text.insert("end", result["top"])

    def show_ai_error(self, error: str):
        error_text = error if error and str(error).strip() else "Unknown AI error"
        if self.last_ai_result is not None:
            self.ai_status.config(text=f"{self.last_ai_result['label']} ({self.last_ai_result['confidence']}) - last result kept")
            self.ai_text.delete("1.0", "end")
            self.ai_text.insert("end", self.last_ai_result["top"])
            self.queue_debug(f"AI error: {error_text}")
        else:
            self.ai_status.config(text="AI error")
            self.ai_text.delete("1.0", "end")
            self.ai_text.insert("end", error_text)

    def on_close(self):
        self.reader.stop()
        self.relay_controller.disconnect(notify=False)
        self.save_settings()
        self.root.destroy()

    def run(self):
        self.root.mainloop()


if __name__ == "__main__":
    App().run()
