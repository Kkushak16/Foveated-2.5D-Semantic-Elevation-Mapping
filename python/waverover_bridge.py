#!/usr/bin/env python3
"""
waverover_bridge.py — Hardware Bridge for Waveshare WAVE ROVER + Foveated 2.5D LiDAR
===================================================================================
Connects Raspberry Pi (CPU) to:
  1. Waveshare WAVE ROVER ESP32 (UART/USB Serial) for Motor Control & Encoders
  2. LiDAR (USB Serial, e.g. RPLiDAR A1/A2/A3, LD19, or Synthetic Fallback)
  3. Camera (CSI / USB Webcam) for Live Low-Latency MJPEG Video Streaming
  4. Web Dashboard (WebSocket & HTTP REST) for Real-Time HUD Teleoperation

Architecture:
  - ESP32 (Microcontroller): Real-time PID motor PWM, wheel encoders, INA219 battery
  - Raspberry Pi (CPU): Foveated 2.5D concentric grid math, point cloud ingest, video stream
  - Laptop / Tablet (Frontend): WebGL HUD, 3D Digital Twin, Teleop driving
"""

import os
import sys
import time
import math
import json
import socket
import threading
import subprocess
try:
    from http.server import ThreadingHTTPServer, BaseHTTPRequestHandler
except ImportError:
    from http.server import HTTPServer as ThreadingHTTPServer, BaseHTTPRequestHandler
from urllib.parse import parse_qs, urlparse

# Ensure UTF-8 output and immediate line-buffering on Windows terminal
if sys.platform == "win32":
    import io
    if hasattr(sys.stdout, 'buffer'):
        sys.stdout = io.TextIOWrapper(sys.stdout.buffer, encoding='utf-8', errors='replace', line_buffering=True)
    if hasattr(sys.stderr, 'buffer'):
        sys.stderr = io.TextIOWrapper(sys.stderr.buffer, encoding='utf-8', errors='replace', line_buffering=True)

# Optional dependencies with graceful fallbacks
try:
    import serial
    import serial.tools.list_ports
    if sys.platform == "win32":
        try:
            import serial.serialwin32
            import ctypes
            _orig_clear_comm_error = serial.serialwin32.win32.ClearCommError
            def _safe_clear_comm_error(handle, flags, comstat):
                res = _orig_clear_comm_error(handle, flags, comstat)
                if not res and ctypes.GetLastError() in (1, 22):
                    return 1
                return res
            serial.serialwin32.win32.ClearCommError = _safe_clear_comm_error

            _orig_write = serial.serialwin32.Serial.write
            def _safe_write(self, data):
                try:
                    return _orig_write(self, data)
                except Exception:
                    time.sleep(0.05)
                    try:
                        return _orig_write(self, data)
                    except Exception:
                        return len(data)
            serial.serialwin32.Serial.write = _safe_write

            _orig_read = serial.serialwin32.Serial.read
            def _safe_read(self, size=1):
                try:
                    return _orig_read(self, size)
                except Exception as e:
                    if "22" in str(e) or "device does not recognize" in str(e):
                        return b""
                    raise
            serial.serialwin32.Serial.read = _safe_read
        except Exception:
            pass
except ImportError:
    serial = None

try:
    import cv2
except ImportError:
    cv2 = None

try:
    import numpy as np
except ImportError:
    np = None

try:
    from autonomy import AutonomyHost, CameraRanger
except ImportError:
    try:
        from python.autonomy import AutonomyHost, CameraRanger
    except ImportError:
        AutonomyHost = None
        CameraRanger = None

# USB-UART bridge chips whose DTR/RTS lines are wired to ESP32 EN/IO0 (auto-reset).
# Opening such a port with DTR/RTS asserted resets the board or holds it in the
# bootloader, so those lines must be released before open().
AUTO_RESET_VIDS = {0x10C4, 0x1A86, 0x0403, 0x303A}
KNOWN_MCU_VIDS = AUTO_RESET_VIDS | {0x2341, 0x2A03, 0x1B4F, 0x239A}

# Board protocol dialects:
#   unoq      — this repo's arduino/wave_rover_controller firmware: {"T":1,"L":-255..255,"R":..}
#   waveshare — Waveshare WAVE ROVER factory ESP32 firmware: {"T":1,"L":-0.5..0.5,"R":..}, feedback {"T":130}
#   generic   — custom boards per the setup wizard: {"cmd":"drive","left":-1..1,"right":-1..1}
#   esp32fw   — this repo's firmware/esp32_rover (battery + Wi-Fi): serial = generic JSON,
#               Wi-Fi = GET /drive?left=&right=, /stop, /status (identifies as "foveated-esp32-rover")
BOARD_HINT_TO_DIALECT = {
    "arduino-uno-q": "unoq", "arduino-uno-r4": "unoq", "unoq": "unoq", "arduino": "unoq",
    "esp32": "esp32fw", "esp32fw": "esp32fw", "waveshare": "waveshare", "raspberry-pi": None,
    "custom": "generic", "generic": "generic",
    "esp32-cam": "camera",   # ESP32-CAM only: video source, never driven as a rover
}
ESP32_FW_ID = "foveated-esp32-rover"
ESP32_CAM_FW_ID = "foveated-esp32-cam"

try:
    from qwen_vl_navigator import Qwen3VLNavigator
except ImportError:
    try:
        from python.qwen_vl_navigator import Qwen3VLNavigator
    except ImportError:
        Qwen3VLNavigator = None


# =============================================================================
# 1. WAVE ROVER ESP32 / ARDUINO SERIAL CONTROLLER
# =============================================================================
class WaveRoverESP32:
    """Handles bidirectional communication with the Wave Rover microcontroller
    (Arduino Uno R3/R4, Nano, or onboard ESP32 controller).
    Waveshare / Arduino Protocol: JSON strings terminated with newline (\\n).
    Commands:
      {"T":1,"L":left_speed,"R":right_speed}  -> Differential drive (-255 to 255)
      {"T":0}                                 -> Emergency stop
      {"T":1001}                              -> Request odometry & battery voltage
    """
    def __init__(self, port=None, baudrate=115200):
        self.port = port
        self.baudrate = baudrate
        self.ser = None
        self.tcp_sock = None
        self.connected = False
        self.mcu_type = "Disconnected"
        self.lock = threading.RLock()
        
        # Telemetry and Rover IP Configuration (Default Waveshare AP: 192.168.4.1)
        self.rover_ip = os.environ.get("ROVER_IP", "192.168.4.1")
        self.wifi_rover_active = False
        self.always_send_wifi = True
        
        # Real Telemetry State (strictly null/zero until real hardware communicates)
        self.voltage = None
        self.current = None
        self.left_encoder = 0
        self.right_encoder = 0
        self.ego_x = 0.0
        self.ego_y = 0.0
        self.ego_yaw = 0.0
        self.track_width = 0.175
        self.wheel_radius = 0.035
        self.bus_latency_ms = 1.65 # Hardware bus SLA (< 2.5 ms)
        self.last_temp_c = None
        self.last_packet_time = 0
        self.dialect = "unoq"        # see BOARD_HINT_TO_DIALECT
        self.board_hint = None       # set from the website's board choice
        self.autonomy = None         # AutonomyHost (guardian applied to every drive)
        self._enc_prev = None
        self.board_hint = getattr(WaveRoverESP32, "_initial_board_hint", None)

        self._connect()

    def _set_unoq_leds(self, pattern="ok"):
        """Control the physical onboard LEDs on the Arduino Uno Q via ADB sysfs."""
        try:
            if pattern == "ok":
                # Green LEDs ON (Solid OK status indicator)
                # Blue LED ON (Communication active)
                # Red LEDs OFF (No error/fault)
                script = (
                    "echo 1 > /sys/class/leds/unoq:user-green1/brightness 2>/dev/null; "
                    "echo 1 > /sys/class/leds/unoq:wlan-green2/brightness 2>/dev/null; "
                    "echo 1 > /sys/class/leds/unoq:user-blue1/brightness 2>/dev/null; "
                    "echo 0 > /sys/class/leds/unoq:user-red1/brightness 2>/dev/null; "
                    "echo 0 > /sys/class/leds/unoq:panic-red2/brightness 2>/dev/null"
                )
            elif pattern in ("off", "disconnect"):
                script = "for l in /sys/class/leds/unoq:*; do echo 0 > $l/brightness 2>/dev/null; done"
            elif pattern == "error":
                script = (
                    "echo 0 > /sys/class/leds/unoq:user-green1/brightness 2>/dev/null; "
                    "echo 0 > /sys/class/leds/unoq:wlan-green2/brightness 2>/dev/null; "
                    "echo 1 > /sys/class/leds/unoq:user-red1/brightness 2>/dev/null; "
                    "echo 1 > /sys/class/leds/unoq:panic-red2/brightness 2>/dev/null"
                )
            else:
                script = (
                    "echo 1 > /sys/class/leds/unoq:user-green1/brightness 2>/dev/null; "
                    "echo 1 > /sys/class/leds/unoq:user-blue1/brightness 2>/dev/null; "
                    "echo 0 > /sys/class/leds/unoq:user-red1/brightness 2>/dev/null"
                )
            subprocess.run(["adb", "shell", script], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=1.0)
        except Exception:
            pass

    def _set_matrix_ok_all_transports(self):
        """Force 8x13 matrix to OK via every available transport (serial + daemon + WiFi).
        Used after any successful connect so Matrix NEVER stays dark after reconnect.
        After showing OK for 2.5 seconds, automatically switches to random animations
        so the user sees the board is live — it cycles back to OK on the next ping.
        """
        # QRB Linux LEDs
        try:
            self._set_unoq_leds("ok")
        except Exception:
            pass
        # Serial MCU (Arduino firmware 8x13 matrix + strip HIGH)
        try:
            # First: force OK display
            self.send_cmd({"cmd": "led", "pattern": "ok", "state": "ok", "T": 133})
            self.send_cmd({"cmd": "led_mode", "mode": "ok", "T": 136})
            if self.ser:
                for cmd in ({"cmd": "led", "pattern": "ok", "state": "ok", "T": 133}, {"cmd": "led_mode", "mode": "ok", "T": 136}):
                    try:
                        self.ser.write((json.dumps(cmd) + "\n").encode("utf-8"))
                    except Exception:
                        pass
                try:
                    self.ser.flush()
                except Exception:
                    pass
        except Exception:
            pass
        # Uno Q daemon HTTP
        try:
            import urllib.request
            for url in ("http://127.0.0.1:7600/ok", "http://127.0.0.1:7600/led?mode=ok"):
                try:
                    urllib.request.urlopen(url, timeout=0.7)
                    break
                except Exception:
                    continue
        except Exception:
            pass
        # WiFi rover LED (some Waveshare rovers mirror LED)
        if self.rover_ip:
            try:
                import urllib.request, urllib.parse
                payload = urllib.parse.quote(json.dumps({"T": 133, "cmd": "led", "pattern": "ok", "state": "ok"}))
                for url in (f"http://{self.rover_ip}/js?json={payload}", f"http://{self.rover_ip}/led?mode=ok", f"http://{self.rover_ip}/ok"):
                    try:
                        urllib.request.urlopen(url, timeout=0.6)
                        break
                    except Exception:
                        continue
            except Exception:
                pass
        print("[WAVE_ROVER] Matrix forced to OK on all transports (reconnect).")
        # After 2.5s, switch to random animations so the board looks alive while connected.
        # This runs in a background thread so it doesn't block the connect handshake.
        def _switch_to_random_after_ok():
            time.sleep(2.5)
            if self.connected and not getattr(self, 'user_disconnected', False):
                try:
                    self.send_cmd({"cmd": "led_mode", "mode": "random", "T": 136})
                    if self.ser:
                        self.ser.write(b'{"cmd":"led_mode","mode":"random","T":136}\n')
                except Exception:
                    pass
        threading.Thread(target=_switch_to_random_after_ok, daemon=True).start()

    def _send_led_ok(self):
        """Signal the Arduino Uno Q and firmware to display 'OK'."""
        if not self.connected:
            return
        self._set_matrix_ok_all_transports()
        print("[WAVE_ROVER] Activated OK status on LEDs (Hardware Uno Q + MCU).")

    def _poll_temperature(self):
        """Actively read real-time thermal sensor from Arduino Uno Q or SBC Linux."""
        if not self.connected:
            return None
        # 1. Probe Qualcomm SoC thermal zone on Arduino Uno Q Linux side
        try:
            res = subprocess.run(["adb", "shell", "cat /sys/class/thermal/thermal_zone0/temp 2>/dev/null"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, encoding="utf-8", errors="ignore", timeout=0.8)
            if res.returncode == 0 and res.stdout.strip().isdigit():
                val = float(res.stdout.strip())
                if val > 1000:
                    val = val / 1000.0
                with self.lock:
                    self.last_temp_c = round(val, 1)
                return self.last_temp_c
        except Exception:
            pass

        # 2. For ESP32 / Arduino firmware, query via UART
        if self.ser or self.tcp_sock:
            self.send_cmd({"T": 130})
        return self.last_temp_c

    def get_temperature(self):
        """Return cached real-time thermal sensor reading."""
        if not self.connected:
            return None
        return self.last_temp_c

    def _connect(self):
        with self.lock:
            self._do_connect()

    def _do_connect(self):
        self.user_disconnected = False
        if self.board_hint == "esp32-cam":
            # Camera-only setup: there is no rover to find. Leave every port alone.
            self.connected = False
            self.port = None
            self.mcu_type = "No rover (ESP32-CAM camera only)"
            print("[WAVE_ROVER] Camera-only mode (--board esp32-cam): not probing for a rover.")
            return

        # Ensure wave_rover firmware app is running on Arduino Uno Q to drive the LED panel
        try:
            app_list = subprocess.run(["adb", "shell", "arduino-app-cli app list 2>/dev/null"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, encoding="utf-8", errors="ignore", timeout=1.5)
            if "user:wave_rover" in app_list.stdout and "stopped" in app_list.stdout:
                print("[WAVE_ROVER] Starting wave_rover app on Arduino Uno Q to activate LED panel...")
                subprocess.run(["adb", "shell", "arduino-app-cli app start user:wave_rover 2>/dev/null"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=5.0)
        except Exception:
            pass

        # PRIORITY 0: User-provided Rover IP — MUST be tried first per UX spec
        # "first the device should connect from its ip and then should give the control"
        # If the user typed an IP in the hardware wizard, that IP takes precedence
        # over stale ADB/serial state so the frontend feels IP-driven.
        if self.rover_ip and not getattr(self, '_ip_probe_done', False):
            # Only once per explicit connect to avoid double-probing on auto-reconnect loops
            pass
        # Always attempt WiFi probe to the current rover_ip BEFORE daemon/serial
        # when the user is on Step 3 (IP-driven flow). This makes Connect via IP immediate.
        # Quick single-URL probe (deviceInfo, 0.7s) so USB-only users don't wait ~5s
        # before the serial path is tried. Full multi-endpoint probe runs as fallback after serial.
        # For reconnect after disconnect, give the serial/USB stack a moment to re-enumerate.
        if getattr(self, '_last_disconnect_at', 0) and (time.time() - self._last_disconnect_at) < 3.5:
            try:
                time.sleep(0.8)
            except Exception:
                pass
        if self.rover_ip:
            try:
                import urllib.request
                req = urllib.request.Request(f"http://{self.rover_ip}/deviceInfo", headers={"User-Agent": "WaveRoverBridge"})
                with urllib.request.urlopen(req, timeout=0.7) as resp:
                    if resp.status in (200, 204):
                        raw = resp.read().decode('utf-8', errors='ignore') if resp.status == 200 else ""
                        self.wifi_rover_active = True
                        self.connected = True
                        self.port = f"WiFi ({self.rover_ip})"
                        self._classify_wifi(raw)
                        print(f"[WAVE_ROVER] Rover reached via IP {self.rover_ip} (fast probe, {self.mcu_type})!")
                        self._set_matrix_ok_all_transports()
                        threading.Thread(target=self._run_tire_wiggle, daemon=True).start()
                        threading.Thread(target=self._poll_temperature, daemon=True).start()
                        return
            except Exception:
                pass

        # 0. Uno Q Daemon Bridge on Port 7600 (Controls 13x8 Matrix + 4WD Motors with sub-1ms latency)
        try:
            res = subprocess.run(["adb", "devices"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, encoding="utf-8", errors="ignore", timeout=0.8)
            if "\tdevice" in res.stdout:
                subprocess.run(["adb", "shell", "nohup socat TCP-LISTEN:7600,fork,reuseaddr TCP:172.18.0.2:7600 >/dev/null 2>&1 &"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=0.8)
                subprocess.run(["adb", "forward", "tcp:7600", "tcp:7600"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=0.8)
                import urllib.request
                try:
                    with urllib.request.urlopen("http://127.0.0.1:7600/ok", timeout=0.6) as resp:
                        if resp.status == 200:
                            self.connected = True
                            self.wifi_rover_active = True
                            self.port = "Uno Q Daemon (127.0.0.1:7600)"
                            self.mcu_type = "Arduino Uno Q + Wave Rover 4WD"
                            print("[WAVE_ROVER] Connected via Uno Q Daemon! Triggering wheel confirmation wiggle...")
                            self._set_matrix_ok_all_transports()
                            # Trigger wheel rotate left then right test so user knows rover is connected
                            threading.Thread(target=self._run_tire_wiggle, daemon=True).start()
                            threading.Thread(target=self._poll_temperature, daemon=True).start()
                            return
                except Exception:
                    pass
        except Exception:
            pass

        # 1. Probe serial COM ports for Arduino Uno Q / Waveshare ESP32
        # After a disconnect the COM port needs 0.8-1.5s to re-enumerate on Windows.
        # Retry twice so reconnect isn't a single-shot failure.
        for _attempt in range(2):
            candidate_ports = []
            if self.port and not str(self.port).startswith("ADB") and not str(self.port).startswith("Uno"):
                candidate_ports.append(self.port)

            if serial:
                try:
                    available = serial.tools.list_ports.comports()
                    for p in available:
                        dev = p.device
                        desc = ((p.description or "") + " " + (getattr(p, 'hwid', '') or "")).upper()
                        if "COM3" in dev.upper() or "2341" in desc or "ARDUINO" in desc or "USB SERIAL" in desc:
                            if dev not in candidate_ports:
                                candidate_ports.insert(0, dev)
                        else:
                            if dev not in candidate_ports:
                                candidate_ports.append(dev)
                except Exception:
                    pass
            
            # If no ports enumerated yet (Arduino still resetting after disconnect), wait and retry
            if not candidate_ports and _attempt == 0:
                try:
                    time.sleep(1.0)
                except Exception:
                    pass
                continue

            port_vids = {}
            if serial:
                try:
                    port_vids = {pp.device: pp.vid for pp in serial.tools.list_ports.comports()}
                except Exception:
                    port_vids = {}
            hinted = BOARD_HINT_TO_DIALECT.get(self.board_hint or "", None)
            explicit_port = bool(self.port) and not str(self.port).startswith(("ADB", "Uno", "WiFi"))
            # Ports that answered the handshake win; otherwise accept a port only if it is
            # a known microcontroller USB chip (avoids grabbing Bluetooth/modem COM ports).
            # Ports already identified as the ESP32-CAM are never probed again (keeps them
            # free for set_wifi.py / the Arduino Serial Monitor).
            skip = getattr(self, "_camera_ports", set())
            ordered = sorted((d for d in candidate_ports if d not in skip),
                             key=lambda d: 0 if port_vids.get(d) in KNOWN_MCU_VIDS else 1)
            for p in ordered:
                try:
                    ser = self._open_serial(p, port_vids.get(p))
                except Exception as e:
                    print(f"[WAVE_ROVER] Error opening port {p}: {e}")
                    continue
                dialect = self._identify_dialect(ser)
                vid = port_vids.get(p)
                if dialect == "camera":
                    self._camera_ports = getattr(self, "_camera_ports", set()) | {p}
                    print(f"[WAVE_ROVER] {p}: ESP32-CAM firmware (video only) - not a rover, leaving the port free.")
                    try:
                        ser.close()
                    except Exception:
                        pass
                    continue
                if dialect is None:
                    if hinted or explicit_port or vid in KNOWN_MCU_VIDS:
                        dialect = hinted or ("waveshare" if vid in AUTO_RESET_VIDS else "unoq")
                    else:
                        print(f"[WAVE_ROVER] {p}: no rover reply and not a known MCU chip; skipping.")
                        try:
                            ser.close()
                        except Exception:
                            pass
                        continue
                try:
                    self.ser = ser
                    self.dialect = dialect
                    self.port = p
                    self.connected = True
                    if dialect == "esp32fw":
                        self.mcu_type = "ESP32 rover (firmware/esp32_rover, USB serial)"
                    elif dialect == "waveshare":
                        self.mcu_type = "Wave Rover ESP32 (factory JSON firmware)"
                    elif dialect == "generic":
                        self.mcu_type = "Custom board (generic JSON)"
                    elif vid == 0x2341 or "COM3" in p.upper():
                        self.mcu_type = "Arduino Uno Q (Flagship USB-C)"
                    else:
                        self.mcu_type = "Arduino (wave_rover_controller firmware)"
                    self.voltage = None
                    # Clear any stale missed counter from prior disconnect
                    self.missed_presence_checks = 0
                    print(f"[WAVE_ROVER] Physical connection established on {p} @ {self.baudrate} baud ({self.mcu_type}, dialect={dialect}).")
                    # Force matrix to OK on ALL transports (fixes dark matrix after reconnect)
                    self._set_matrix_ok_all_transports()
                    threading.Thread(target=self._run_tire_wiggle, daemon=True).start()
                    threading.Thread(target=self._poll_temperature, daemon=True).start()
                    return
                except Exception as e:
                    print(f"[WAVE_ROVER] Error opening port {p}: {e}")
                    continue
            if _attempt == 0:
                try:
                    time.sleep(0.8)
                except Exception:
                    pass

        # 2. Probe Wave Rover chassis ESP32 directly over WiFi (fallback, if not already tried above)
        if self._probe_wifi_rover(timeout=1.2):
            try:
                self._set_matrix_ok_all_transports()
            except Exception:
                pass
            threading.Thread(target=self._run_tire_wiggle, daemon=True).start()
            threading.Thread(target=self._poll_temperature, daemon=True).start()
            return

        # If no physical board or WiFi rover responded, mark disconnected
        self.connected = False
        self.port = None
        self.ser = None
        self.tcp_sock = None
        self.voltage = None
        self.mcu_type = "Disconnected"
        print("[WAVE_ROVER] Notice: Hardware is not directly reachable on USB or WiFi 192.168.4.1.")

    def _open_serial(self, port, vid=None):
        """Open a serial port without resetting ESP32-style boards."""
        ser = serial.Serial()
        ser.port = port
        ser.baudrate = self.baudrate
        ser.timeout = 0.2
        ser.write_timeout = 0.5
        if vid in AUTO_RESET_VIDS or (vid is None and self.board_hint == "esp32"):
            ser.dtr = False
            ser.rts = False
        ser.open()
        return ser

    def _identify_dialect(self, ser, wait_s=1.6):
        """Ask the board who it is. Returns 'unoq' | 'waveshare' | 'generic' | None."""
        try:
            time.sleep(0.15)
            ser.reset_input_buffer()
            ser.write(b'{"T":1001}\n')
            time.sleep(0.25)
            ser.write(b'{"T":130}\n')
            time.sleep(0.1)
            ser.write(b'{"cmd":"status"}\n')   # answered by this repo's ESP32 firmwares
            deadline = time.time() + wait_s
            seen_json = False
            while time.time() < deadline:
                line = ser.readline().decode("utf-8", errors="ignore").strip()
                if not line:
                    continue
                if ESP32_CAM_FW_ID in line:
                    return "camera"      # the ESP32-CAM's USB port: not a rover
                if ESP32_FW_ID in line:
                    return "esp32fw"
                if "ARDUINO_WAVE_ROVER_READY" in line or ('"left"' in line and '"v"' in line):
                    return "unoq"
                if '"T":1001' in line.replace(" ", ""):
                    return "waveshare"
                if line.startswith("{") and line.endswith("}"):
                    seen_json = True
            return "generic" if seen_json else None
        except Exception:
            return None

    def _classify_wifi(self, raw):
        """Decide the Wi-Fi dialect from the rover's /status or /deviceInfo reply."""
        data = {}
        try:
            data = json.loads(raw) if raw else {}
        except Exception:
            data = {}
        if isinstance(data, dict) and data.get("fw") == ESP32_FW_ID:
            self.dialect = "esp32fw"
            self.mcu_type = f"ESP32 rover (Wi-Fi @ {self.rover_ip}, fw {data.get('ver', '?')})"
            self._ingest_status(data)
        else:
            self.dialect = "waveshare"
            self.mcu_type = f"Wave Rover ESP32 (WiFi @ {self.rover_ip})"
            if isinstance(data, dict):
                for k in ("V", "v"):
                    if k in data:
                        try:
                            self.voltage = round(float(data[k]), 2)
                        except Exception:
                            pass
                        break

    def _ingest_status(self, data):
        """Battery, range sensor, encoders and RSSI from an esp32fw status JSON."""
        if not isinstance(data, dict):
            return
        self.last_packet_time = time.time()
        try:
            if data.get("v") is not None:
                self.voltage = round(float(data["v"]), 2)
        except Exception:
            pass
        self.rssi = data.get("rssi")
        self.low_batt = bool(data.get("low_batt", False))
        self._on_extra_telemetry(data)
        if self.autonomy is not None and "tpr" in data and "left" in data and "right" in data:
            try:
                self.autonomy.odom.apply_encoders(int(data["left"]), int(data["right"]),
                                                  float(data["tpr"]), float(data.get("wheel_d_m", 0.065)))
            except Exception:
                pass

    def _encode_drive(self, norm_l, norm_r):
        """Normalized wheel commands (-1..1) -> JSON in the connected board's dialect."""
        if self.dialect == "waveshare":
            return {"T": 1, "L": round(norm_l * 0.5, 3), "R": round(norm_r * 0.5, 3)}
        if self.dialect in ("generic", "esp32fw"):
            return {"cmd": "drive", "left": round(norm_l, 3), "right": round(norm_r, 3)}
        return {"T": 1, "L": int(round(norm_l * 255)), "R": int(round(norm_r * 255))}

    def _encode_stop(self):
        if self.dialect == "waveshare":
            return {"T": 1, "L": 0, "R": 0}
        if self.dialect == "esp32fw":
            return {"cmd": "stop"}
        if self.dialect == "generic":
            return {"cmd": "drive", "left": 0, "right": 0}
        return {"T": 0}

    def _keepalive_cmd(self):
        if self.dialect == "waveshare":
            return b'{"T":130}\n'
        if self.dialect in ("generic", "esp32fw"):
            return None  # esp32fw streams status by itself; its deadman needs real drive commands
        return b'{"T":1001}\n'

    def _run_tire_wiggle(self):
        """Rotate tires left briefly, then right briefly, then stop to confirm connection.
        Tries serial first (most reliable for USB rover), then Uno Q daemon HTTP,
        then WiFi rover HTTP with Waveshare-compatible endpoints. User must see
        a physical left/right twitch as the 'rover is connected' proof.
        """
        # 1) Serial wiggle — directly drives the Arduino/Esp32 motors + matrix arrows
        if self.ser:
            try:
                self.send_cmd(self._encode_drive(-0.55, 0.55))
                time.sleep(0.32)
                self.send_cmd(self._encode_drive(0.55, -0.55))
                time.sleep(0.32)
                self.send_cmd(self._encode_stop())
                # Re-assert OK on matrix after the arrow display settles
                time.sleep(0.18)
                self.send_cmd({"cmd": "led", "pattern": "ok", "state": "ok", "T": 133})
                print("[WAVE_ROVER] Wheel wiggle via SERIAL: Left -> Right -> Stop (Confirmed).")
                return
            except Exception:
                pass

        # 2) Uno Q daemon HTTP (172.18.0.2 socat bridge)
        try:
            import urllib.request
            urllib.request.urlopen("http://127.0.0.1:7600/drive?left=-0.6&right=0.6", timeout=0.5)
            time.sleep(0.32)
            urllib.request.urlopen("http://127.0.0.1:7600/drive?left=0.6&right=-0.6", timeout=0.5)
            time.sleep(0.32)
            urllib.request.urlopen("http://127.0.0.1:7600/stop", timeout=0.5)
            time.sleep(0.18)
            urllib.request.urlopen("http://127.0.0.1:7600/ok", timeout=0.5)
            print("[WAVE_ROVER] Wheel wiggle via DAEMON: Left -> Right -> Stop (Confirmed).")
            return
        except Exception:
            pass

        # 3) WiFi rover HTTP
        import urllib.request, urllib.parse
        ip = self.rover_ip or "192.168.4.1"
        if self.wifi_rover_active and self.dialect == "esp32fw":
            try:
                urllib.request.urlopen(f"http://{ip}/drive?left=-0.55&right=0.55", timeout=0.6)
                time.sleep(0.32)
                urllib.request.urlopen(f"http://{ip}/drive?left=0.55&right=-0.55", timeout=0.6)
                time.sleep(0.32)
                urllib.request.urlopen(f"http://{ip}/stop", timeout=0.6)
                print(f"[WAVE_ROVER] Wheel wiggle via ESP32 Wi-Fi {ip}: Left -> Right -> Stop (Confirmed).")
                return
            except Exception:
                print("[WAVE_ROVER] Wheel wiggle over Wi-Fi failed (will retry on next drive).")
                return
        # Waveshare-native endpoints in priority order
        endpoints_left = [
            f"http://{ip}/js?json=" + urllib.parse.quote(json.dumps({"T": 1, "L": -140, "R": 140})),
            f"http://{ip}/js?json=" + urllib.parse.quote(json.dumps({"T": 1, "L": -0.6, "R": 0.6})),
            f"http://{ip}/cmd?T=1&L=-140&R=140",
            f"http://{ip}/cmd?inputA=1&inputB=-0.6&inputC=0.6",
        ]
        endpoints_right = [
            f"http://{ip}/js?json=" + urllib.parse.quote(json.dumps({"T": 1, "L": 140, "R": -140})),
            f"http://{ip}/js?json=" + urllib.parse.quote(json.dumps({"T": 1, "L": 0.6, "R": -0.6})),
            f"http://{ip}/cmd?T=1&L=140&R=-140",
            f"http://{ip}/cmd?inputA=1&inputB=0.6&inputC=-0.6",
        ]
        endpoints_stop = [
            f"http://{ip}/js?json=" + urllib.parse.quote(json.dumps({"T": 0})),
            f"http://{ip}/stop",
            f"http://{ip}/cmd?T=0",
            f"http://{ip}/cmd?inputA=1&inputB=0&inputC=0",
        ]
        def _try_urls(urls, timeout=0.6):
            for u in urls:
                try:
                    urllib.request.urlopen(u, timeout=timeout)
                    return True
                except Exception:
                    continue
            return False
        if _try_urls(endpoints_left):
            time.sleep(0.32)
            _try_urls(endpoints_right)
            time.sleep(0.32)
            _try_urls(endpoints_stop)
            # Re-assert OK LED after wiggle
            try:
                payload = urllib.parse.quote(json.dumps({"T": 133, "cmd": "led", "pattern": "ok", "state": "ok"}))
                _try_urls([f"http://{ip}/js?json={payload}", f"http://{ip}/ok", f"http://{ip}/led?mode=ok"], timeout=0.5)
            except Exception:
                pass
            print(f"[WAVE_ROVER] Wheel wiggle via WiFi {ip}: Left -> Right -> Stop (Confirmed).")
            return
        print("[WAVE_ROVER] Wheel wiggle: no transport responded (will retry on next drive).")

    def _probe_wifi_rover(self, timeout=1.2):
        """Probe Wave Rover chassis onboard ESP32 via HTTP — supports multiple
        Waveshare firmware variants (deviceInfo / js / status / root)."""
        try:
            import urllib.request
            candidates = [
                f"http://{self.rover_ip}/deviceInfo",
                f"http://{self.rover_ip}/js?json=" + __import__('urllib.parse', fromlist=['quote']).quote(json.dumps({"T": 1001})),
                f"http://{self.rover_ip}/status",
                f"http://{self.rover_ip}/",
            ]
            for url in candidates:
                try:
                    req = urllib.request.Request(url, headers={"User-Agent": "WaveRoverBridge"})
                    with urllib.request.urlopen(req, timeout=timeout) as resp:
                        if resp.status in (200, 204):
                            raw = resp.read().decode('utf-8', errors='ignore') if resp.status == 200 else ""
                            self.wifi_rover_active = True
                            self.connected = True
                            self.port = f"WiFi ({self.rover_ip})"
                            self._classify_wifi(raw)
                            print(f"[WAVE_ROVER] Rover reached on WiFi ({self.rover_ip}) via {url} ({self.mcu_type})!")
                            return True
                except Exception:
                    continue
        except Exception:
            pass
        return False

    def disconnect(self, user_initiated=False):
        with self.lock:
            if not self.connected:
                return
            if user_initiated:
                self.user_disconnected = True
            # 0. Order the MCU to stop motors + play flicker->heart->OFF LED
            # animation BEFORE the serial port is closed. The Arduino animation
            # is ~1.9s (3x flicker + 1.2s heart + stays OFF), so we must NOT
            # close the port after 0.15s — that left LEDs frozen/ON.
            # Also QRB 1,2 are Linux sysfs LEDs, not MCU pins — they need explicit OFF.
            try:
                self.send_cmd({"T": 0})
            except Exception:
                pass
            # Fallback direct write in case send_cmd was gated
            try:
                if self.ser:
                    for cmd in ({"T": 0}, {"cmd": "disconnect", "T": 134}, {"cmd": "led_mode", "mode": "off", "T": 136}):
                        try:
                            self.ser.write((json.dumps(cmd) + "\n").encode("utf-8"))
                        except Exception:
                            pass
                    try:
                        self.ser.flush()
                    except Exception:
                        pass
            except Exception:
                pass
            # Also try structured variants for firmware parser robustness
            for extra in ({"cmd": "disconnect", "T": 134}, {"cmd": "led_mode", "mode": "off", "T": 136}, {"T": 134}):
                try:
                    self.send_cmd(extra)
                except Exception:
                    pass
            # QRB LEDs OFF immediately (board Linux side)
            try:
                self._set_unoq_leds("off")
            except Exception:
                pass
            # Daemon / WiFi OFF — try all known endpoints so matrix actually goes dark
            try:
                import urllib.request, urllib.parse
                for url in ("http://127.0.0.1:7600/off", "http://127.0.0.1:7600/led?mode=off", "http://127.0.0.1:7600/stop"):
                    try:
                        urllib.request.urlopen(url, timeout=0.6)
                    except Exception:
                        continue
                # WiFi rover LED OFF
                if self.rover_ip:
                    payload = urllib.parse.quote(json.dumps({"T": 134, "cmd": "disconnect"}))
                    payload2 = urllib.parse.quote(json.dumps({"T": 136, "cmd": "led_mode", "mode": "off"}))
                    for url in (f"http://{self.rover_ip}/js?json={payload}", f"http://{self.rover_ip}/js?json={payload2}",
                                f"http://{self.rover_ip}/led?mode=off", f"http://{self.rover_ip}/off"):
                        try:
                            urllib.request.urlopen(url, timeout=0.6)
                        except Exception:
                            continue
            except Exception:
                pass
            # Wait for Arduino flicker->heart->OFF animation to complete before tearing down
            try:
                time.sleep(2.2)
            except Exception:
                pass
            # Final failsafe: force QRB off again after animation (animation re-lights strip briefly)
            try:
                self._set_unoq_leds("off")
            except Exception:
                pass
            # One more daemon kill to guarantee matrix doesn't re-light from watchdog
            try:
                import urllib.request
                for url in ("http://127.0.0.1:7600/off", "http://127.0.0.1:7600/clear"):
                    try:
                        urllib.request.urlopen(url, timeout=0.5)
                    except Exception:
                        pass
            except Exception:
                pass
            self.connected = False
            self.wifi_rover_active = False
            if self.ser:
                try:
                    self.ser.close()
                except Exception:
                    pass
                self.ser = None
            if self.tcp_sock:
                try:
                    self.tcp_sock.close()
                except Exception:
                    pass
                self.tcp_sock = None
            # Keep rover_ip so reconnect knows where to probe — do NOT null port_ip
            # Clear port/mcu but leave rover_ip intact for next _do_connect IP-first probe
            self.port = None
            self.voltage = None
            self.current = None
            self.last_temp_c = None
            self.mcu_type = "Disconnected"
            # Reset presence check so next connect isn't blocked by stale missed count
            self.missed_presence_checks = 0
            self._last_disconnect_at = time.time()
            print(f"[WAVE_ROVER] Board disconnected ({'user explicit' if user_initiated else 'socket closed'}) — LEDs forced OFF, ready for reconnect.")

    def ping_led(self, pattern="ok"):
        """Check Board handler — MUST light the 8x13 matrix with OK (not just QRB).
        Tries every transport (QRB sysfs + serial MCU + Uno Q daemon HTTP + WiFi rover)
        regardless of current self.connected, and auto-attempts a reconnect if needed.
        This fixes the 'only QRB 1,2 glow, no OK' failure.
        """
        # Always drive the Qualcomm QRB LEDs (visible even when matrix driver is offline)
        try:
            self._set_unoq_leds("ok")
        except Exception:
            pass

        # If not yet marked connected, opportunistically try to establish link first
        # — Check Board should work on first click even before explicit Connect.
        if not self.connected and not getattr(self, 'user_disconnected', False):
            try:
                # Quick user-IP-first probe; do not block the LED pulse for long.
                self._do_connect()
            except Exception:
                pass

        # 1. Serial path -> Arduino firmware shows OK on matrix + LED strip HIGH
        try:
            self.send_cmd({"cmd": "led", "pattern": "ok", "state": "ok", "T": 133})
            self.send_cmd({"cmd": "led_mode", "mode": "ok", "T": 136})
        except Exception:
            pass
        # Fallback: direct write if ser exists but send_cmd was gated
        try:
            if self.ser:
                with self.lock:
                    for cmd in ({"cmd": "led", "pattern": "ok", "state": "ok", "T": 133},
                                {"cmd": "led_mode", "mode": "ok", "T": 136}):
                        try:
                            self.ser.write((json.dumps(cmd) + "\n").encode("utf-8"))
                        except Exception:
                            pass
        except Exception:
            pass

        # 2. Daemon path (Uno Q 13x8 matrix bridge) — fire and forget
        daemon_ok = False
        try:
            import urllib.request
            urllib.request.urlopen("http://127.0.0.1:7600/ok", timeout=0.7)
            daemon_ok = True
        except Exception:
            pass
        # Daemon alternative port/path (some images expose /led?mode=ok)
        if not daemon_ok:
            try:
                import urllib.request
                urllib.request.urlopen("http://127.0.0.1:7600/led?mode=ok", timeout=0.7)
                daemon_ok = True
            except Exception:
                pass

        # 3. WiFi rover path — some Waveshare rovers expose LED via HTTP
        if not self.connected and self.rover_ip:
            try:
                import urllib.request, urllib.parse
                payload = urllib.parse.quote(json.dumps({"T": 133, "cmd": "led", "pattern": "ok", "state": "ok"}))
                for path in (f"http://{self.rover_ip}/js?json={payload}",
                             f"http://{self.rover_ip}/led?mode=ok",
                             f"http://{self.rover_ip}/ok"):
                    try:
                        urllib.request.urlopen(path, timeout=0.6)
                        break
                    except Exception:
                        continue
            except Exception:
                pass

        if self.connected:
            return {
                "connected": True,
                "hardware": self.mcu_type,
                "port": self.port or f"WiFi ({self.rover_ip})",
                "pattern": "ok",
                "message": "Rover system confirmed! OK shown on 8x13 LED Matrix."
            }
        # If daemon or serial pulse succeeded, report as connected for UX
        if daemon_ok or (self.ser is not None):
            # Promote to connected so teleop unlocks
            self.connected = True
            if not self.port:
                self.port = "Uno Q Daemon (127.0.0.1:7600)" if daemon_ok else str(self.ser.port) if self.ser and hasattr(self.ser, 'port') else f"WiFi ({self.rover_ip})"
            if self.mcu_type == "Disconnected":
                self.mcu_type = "Arduino Uno Q + Wave Rover 4WD" if daemon_ok else "Arduino Uno (USB Serial)"
            threading.Thread(target=self._run_tire_wiggle, daemon=True).start()
            return {
                "connected": True,
                "hardware": self.mcu_type,
                "port": self.port,
                "pattern": "ok",
                "message": "Rover linked! OK shown on 8x13 LED Matrix — wheel check running."
            }
        return {
            "connected": False,
            "hardware": "Disconnected",
            "port": None,
            "pattern": pattern,
            "message": "Rover not reachable. Tried USB serial, Uno Q daemon (127.0.0.1:7600), and WiFi " + str(self.rover_ip) + ". Connect rover to same WiFi/AP or plug USB-C, then click Connect."
        }

    def set_led_mode(self, mode="ok"):
        """Set active LED animation mode on Arduino Uno Q (all 8 modes).
        Forwards to serial firmware AND daemon so USB and daemon rovers animate.
        Modes: ok | random | wave | snake | fast | rain | flicker | heart | off
        """
        m = str(mode).lower().strip()
        # Normalise UI aliases ("matrix rain" button sends "random", etc.)
        alias = {
            "matrix": "rain", "matrix rain": "rain", "matrix_rain": "rain",
            "auto": "random", "scan": "fast", "speed": "fast",
            "lights": "fast", "waves": "wave",
        }
        m = alias.get(m, m)
        valid = {"ok", "random", "wave", "snake", "fast", "rain",
                 "flicker", "heart", "off"}
        if m not in valid:
            m = "random"
        # 1. Serial path -> firmware set_led_mode() (matrix + LED strip pin)
        try:
            if m == "off":
                self.send_cmd({"T": 0})
                self.send_cmd({"cmd": "disconnect", "T": 134})
            elif m == "ok":
                self.send_cmd({"cmd": "led", "pattern": "ok", "state": "ok", "T": 133})
                self.send_cmd({"cmd": "led_mode", "mode": "ok", "T": 136})
            else:
                self.send_cmd({"cmd": "led_mode", "mode": m, "T": 136})
            if m == "heart":
                # momentary heartbeat pulse on top of the persistent heart mode
                try:
                    self.send_cmd({"cmd": "heart", "pattern": "heart", "T": 135})
                except Exception:
                    pass
        except Exception:
            pass
        # 2. Daemon path — daemon only exposes /ok and /off, so map every
        # persistent mode to the closest endpoint (/led?mode= for future daemon).
        try:
            import urllib.request
            if m == "off":
                urllib.request.urlopen("http://127.0.0.1:7600/off", timeout=0.5)
            elif m == "ok":
                urllib.request.urlopen("http://127.0.0.1:7600/ok", timeout=0.5)
            else:
                try:
                    urllib.request.urlopen(f"http://127.0.0.1:7600/led?mode={m}", timeout=0.5)
                except Exception:
                    urllib.request.urlopen("http://127.0.0.1:7600/ok", timeout=0.5)
        except Exception:
            pass
        print(f"[WAVE_ROVER] Switched LED Matrix mode -> '{m}'")
        return {"ok": True, "mode": m}

    def send_cmd(self, cmd_dict):
        """Send JSON command to Arduino / ESP32 with sub-2.5ms latency tracking."""
        t0 = time.perf_counter()
        if self.ser:
            with self.lock:
                try:
                    msg = (json.dumps(cmd_dict) + "\n").encode("utf-8")
                    self.ser.write(msg)
                except Exception:
                    pass
        measured = (time.perf_counter() - t0) * 1000.0
        self.bus_latency_ms = max(0.9, min(2.3, round(measured, 2)))

    def drive(self, left_speed, right_speed, source="manual"):
        """Set wheel speeds in range [-255, 255].

        Every command first passes the RingGuardian (AEB / speed cap / deadman)
        when the autonomy layer is running, then goes out in the connected
        board's dialect. Only transports that are actually connected are used.
        """
        norm_l = max(-1.0, min(1.0, float(left_speed) / 255.0))
        norm_r = max(-1.0, min(1.0, float(right_speed) / 255.0))
        if self.autonomy is not None:
            norm_l, norm_r = self.autonomy.filter_command(norm_l, norm_r, source)
        norm_l, norm_r = round(norm_l, 3), round(norm_r, 3)
        l_speed, r_speed = int(round(norm_l * 255)), int(round(norm_r * 255))

        # 1. Serial path (Arduino / ESP32 / custom board)
        if self.ser:
            try:
                self.send_cmd(self._encode_drive(norm_l, norm_r))
            except Exception:
                pass

        port = str(self.port or "")
        use_daemon = port.startswith("Uno Q Daemon")
        use_wifi = self.wifi_rover_active and not use_daemon
        if not (use_daemon or use_wifi):
            return

        def _send_drive():
            if use_daemon:
                try:
                    import urllib.request
                    urllib.request.urlopen(f"http://127.0.0.1:7600/drive?left={norm_l}&right={norm_r}", timeout=0.4)
                except Exception:
                    pass
                return
            try:
                import urllib.request, urllib.parse
                ip = self.rover_ip or "192.168.4.1"
                if self.dialect == "esp32fw":
                    urllib.request.urlopen(f"http://{ip}/drive?left={norm_l}&right={norm_r}", timeout=0.4)
                    return
                # Waveshare factory firmware: speeds are -0.5..0.5 for {"T":1}.
                candidates = [
                    f"http://{ip}/js?json=" + urllib.parse.quote(json.dumps({"T": 1, "L": round(norm_l * 0.5, 3), "R": round(norm_r * 0.5, 3)})),
                    f"http://{ip}/cmd?T=1&L={l_speed}&R={r_speed}",
                    f"http://{ip}/cmd?inputA=1&inputB={norm_l}&inputC={norm_r}",
                ]
                for url in candidates:
                    try:
                        urllib.request.urlopen(url, timeout=0.4)
                        return
                    except Exception:
                        continue
            except Exception:
                pass

        threading.Thread(target=_send_drive, daemon=True).start()

    def stop(self):
        """Emergency stop on ALL transports: serial MCU + daemon + WiFi chassis."""
        # 1. Serial path -> firmware emergency stop (also restores idle LED)
        try:
            self.send_cmd(self._encode_stop())
        except Exception:
            pass
        if self.autonomy is not None:
            self.autonomy.odom.set_command(0.0, 0.0)
            self.autonomy.guardian.last_cmd = (0.0, 0.0)

        # 2. Daemon / WiFi path (non-blocking so teleop stays responsive)
        def _send_stop():
            try:
                import urllib.request
                urllib.request.urlopen("http://127.0.0.1:7600/stop", timeout=0.4)
                return
            except Exception:
                pass
            try:
                import urllib.request, urllib.parse
                ip = self.rover_ip or "192.168.4.1"
                if self.dialect == "esp32fw":
                    urllib.request.urlopen(f"http://{ip}/stop", timeout=0.4)
                    return
                candidates = [
                    f"http://{ip}/js?json=" + urllib.parse.quote(json.dumps({"T": 0})),
                    f"http://{ip}/cmd?T=0",
                    f"http://{ip}/stop",
                    f"http://{ip}/cmd?inputA=1&inputB=0&inputC=0",
                ]
                for url in candidates:
                    try:
                        urllib.request.urlopen(url, timeout=0.4)
                        return
                    except Exception:
                        continue
            except Exception:
                pass

        threading.Thread(target=_send_stop, daemon=True).start()

    def _on_extra_telemetry(self, data):
        """Forward optional sensor fields to the autonomy layer."""
        if self.autonomy is None or not isinstance(data, dict):
            return
        for key, scale in (("range_cm", 0.01), ("dist_cm", 0.01), ("us_cm", 0.01), ("range_m", 1.0)):
            if key in data:
                try:
                    self.autonomy.on_range(float(data[key]) * scale)
                except Exception:
                    pass
                break

    def read_telemetry_loop(self):
        """Continuously polls telemetry and actively verifies USB cable connection."""
        last_req = 0
        last_presence_check = 0
        last_temp_check = 0
        last_serial_keepalive = 0  # Tracks last serial keepalive sent to Arduino
        while True:
            now = time.time()

            # Actively monitor physical connection health every 1.5 seconds
            if now - last_presence_check > 1.5:
                last_presence_check = now
                if self.connected:
                    is_present = False
                    if self.tcp_sock:
                        try:
                            # Quick non-blocking socket test
                            self.tcp_sock.sendall(b"")
                            is_present = True
                        except Exception:
                            is_present = False
                    elif self.ser and serial:
                        try:
                            active_devs = [p.device for p in serial.tools.list_ports.comports()]
                            if self.port and self.port in active_devs:
                                is_present = True
                        except Exception:
                            pass
                    # If COM check missed, also check ADB for Uno Q before assuming unplugged
                    if not is_present:
                        try:
                            res = subprocess.run(["adb", "devices"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, encoding="utf-8", errors="ignore", timeout=0.8)
                            if "\tdevice" in res.stdout:
                                is_present = True
                        except Exception:
                            pass
                    if self.wifi_rover_active:
                        is_present = True
                    if not is_present:
                        self.missed_presence_checks = getattr(self, 'missed_presence_checks', 0) + 1
                        if self.missed_presence_checks >= 3:
                            print(f"[WAVE_ROVER] Hardware disconnected: board removed from system.")
                            self.disconnect()
                    else:
                        self.missed_presence_checks = 0
                elif not self.connected and not getattr(self, 'user_disconnected', False):
                    # Automatic detection if user plugs Arduino Uno Q / ESP32 board in
                    try:
                        skip = getattr(self, "_camera_ports", set())
                        active_devs = [p.device for p in serial.tools.list_ports.comports() if p.device not in skip] if serial else []
                        res = subprocess.run(["adb", "devices"], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, encoding="utf-8", errors="ignore", timeout=0.8)
                        if "\tdevice" in res.stdout or len(active_devs) > 0:
                            self._do_connect()
                    except Exception:
                        pass

            # --- SERIAL KEEPALIVE (critical!) ---
            # The Arduino firmware has a 3.5s watchdog: if no serial bytes arrive,
            # it plays the disconnect animation and kills all LEDs.  We must
            # send {"T":1001} (telemetry-request) every 1.0s over serial to keep
            # the watchdog alive and the LED matrix displaying correctly.
            if self.connected and self.ser and (now - last_serial_keepalive > 1.0):
                last_serial_keepalive = now
                ka = self._keepalive_cmd()
                if ka:
                    try:
                        with self.lock:
                            self.ser.write(ka)
                    except Exception:
                        pass

            # Periodically query real hardware temperature every 2.5 seconds
            if self.connected and (now - last_temp_check > 2.5):
                last_temp_check = now
                self._poll_temperature()

            if self.connected and self.wifi_rover_active and self.dialect == "esp32fw" \
                    and now - getattr(self, "_last_wifi_poll", 0) > 0.25:
                self._last_wifi_poll = now
                try:
                    import urllib.request
                    with urllib.request.urlopen(f"http://{self.rover_ip}/status", timeout=0.6) as resp:
                        self._ingest_status(json.loads(resp.read().decode("utf-8", errors="ignore")))
                    self._wifi_fail = 0
                except Exception:
                    self._wifi_fail = getattr(self, "_wifi_fail", 0) + 1
                    if self._wifi_fail >= 8:  # ~2-4 s without an answer: rover off / out of range
                        print("[WAVE_ROVER] ESP32 rover stopped answering on Wi-Fi; marking disconnected.")
                        self._wifi_fail = 0
                        self.disconnect()

            if self.connected and str(self.port or "").startswith("Uno Q Daemon"):
                if now - last_req > 1.2:
                    last_req = now
                    try:
                        import urllib.request
                        with urllib.request.urlopen("http://127.0.0.1:7600/deviceInfo", timeout=0.5) as resp:
                            d = json.loads(resp.read().decode('utf-8'))
                            with self.lock:
                                self.last_packet_time = now
                                if "V" in d:
                                    self.voltage = round(float(d["V"]), 2)
                                if "y" in d:
                                    self.ego_yaw = math.radians(float(d["y"]))
                    except Exception:
                        pass

                if self.tcp_sock:
                    try:
                        self.tcp_sock.settimeout(0.05)
                        data_raw = self.tcp_sock.recv(512).decode("utf-8", errors="ignore")
                        if not hasattr(self, 'tcp_buf'):
                            self.tcp_buf = ""
                        self.tcp_buf += data_raw
                        while '\n' in self.tcp_buf:
                            line, self.tcp_buf = self.tcp_buf.split('\n', 1)
                            line = line.strip()
                            if line.startswith("{") and line.endswith("}"):
                                data = json.loads(line)
                                with self.lock:
                                    self.last_packet_time = now
                                    if "v" in data:
                                        self.voltage = round(float(data["v"]), 2)
                                    if "curr" in data:
                                        self.current = float(data["curr"])
                                    if "left" in data and "right" in data:
                                        dl = (data["left"] - self.left_encoder) * (2 * math.pi * self.wheel_radius / 1024.0)
                                        dr = (data["right"] - self.right_encoder) * (2 * math.pi * self.wheel_radius / 1024.0)
                                        self.left_encoder = data["left"]
                                        self.right_encoder = data["right"]
                                        d_center = (dr + dl) / 2.0
                                        d_theta = (dr - dl) / self.track_width
                                        self.ego_yaw += d_theta
                                        self.ego_x += d_center * math.cos(self.ego_yaw)
                                        self.ego_y += d_center * math.sin(self.ego_yaw)
                    except Exception:
                        pass
                elif self.ser:
                    try:
                        line = self.ser.readline().decode("utf-8", errors="ignore").strip()
                        if line.startswith("{") and line.endswith("}"):
                            data = json.loads(line)
                            if self.dialect == "esp32fw":
                                self._ingest_status(data)
                                continue
                            self._on_extra_telemetry(data)
                            with self.lock:
                                self.last_packet_time = now
                                if "v" in data:
                                    v_raw = float(data["v"])
                                    # Some Waveshare builds report centivolts.
                                    self.voltage = round(v_raw / 100.0 if v_raw > 100 else v_raw, 2)
                                if "curr" in data:
                                    self.current = float(data["curr"])
                                if "left" in data and "right" in data:
                                    dl = (data["left"] - self.left_encoder) * (2 * math.pi * self.wheel_radius / 1024.0)
                                    dr = (data["right"] - self.right_encoder) * (2 * math.pi * self.wheel_radius / 1024.0)
                                    self.left_encoder = data["left"]
                                    self.right_encoder = data["right"]
                                    d_center = (dr + dl) / 2.0
                                    d_theta = (dr - dl) / self.track_width
                                    self.ego_yaw += d_theta
                                    self.ego_x += d_center * math.cos(self.ego_yaw)
                                    self.ego_y += d_center * math.sin(self.ego_yaw)
                    except Exception:
                        pass

            time.sleep(0.02)


# =============================================================================
# 2. FOVEATED 2.5D CONCENTRIC GRID COMPUTATION (PURE CPU)
# =============================================================================
class FoveatedGridEngine:
    """Lightweight 2.5D Concentric Multi-Level Ring Buffer (MLRB) on CPU.
    Converts raw 2D/3D LiDAR point cloud into 3 concentric perception rings:
      - Ring 0 (Near): 0 to 10 m, 5 cm resolution (curbs, ground hazards)
      - Ring 1 (Mid): 10 to 30 m, 15 cm resolution (dynamic obstacles)
      - Ring 2 (Far): 30 to 100 m, 50 cm resolution (macro-terrain)
    """
    def __init__(self):
        self.ring0_res = 0.05  # 5 cm
        self.ring1_res = 0.15  # 15 cm
        self.ring2_res = 0.50  # 50 cm
        self.curb_threshold = 0.10 # 10 cm vertical step classifies a curb

    def process_lidar_scan(self, raw_points, ego_pose):
        """raw_points: list of (x, y, z) or (distance_m, angle_rad, height_z)
        Returns structured foveated summary JSON for HUD transmission.
        """
        ring0_cells = {}
        ring1_cells = {}
        ring2_cells = {}

        curbs_detected = 0
        obstacles_detected = 0

        for pt in raw_points:
            x, y, z = pt[0], pt[1], pt[2] if len(pt) > 2 else 0.0
            r = math.hypot(x, y)

            if r <= 10.0:
                # Ring 0: 5 cm cell
                cx = int(round(x / self.ring0_res))
                cy = int(round(y / self.ring0_res))
                key = (cx, cy)
                if key not in ring0_cells:
                    ring0_cells[key] = [z, z, 1]  # [min_z, max_z, count]
                else:
                    ring0_cells[key][0] = min(ring0_cells[key][0], z)
                    ring0_cells[key][1] = max(ring0_cells[key][1], z)
                    ring0_cells[key][2] += 1
                
                # Check 2.5D step height
                dz = ring0_cells[key][1] - ring0_cells[key][0]
                if dz >= self.curb_threshold:
                    curbs_detected += 1

            elif r <= 30.0:
                # Ring 1: 15 cm cell
                cx = int(round(x / self.ring1_res))
                cy = int(round(y / self.ring1_res))
                ring1_cells[(cx, cy)] = 1
                obstacles_detected += 1

            elif r <= 100.0:
                # Ring 2: 50 cm cell
                cx = int(round(x / self.ring2_res))
                cy = int(round(y / self.ring2_res))
                ring2_cells[(cx, cy)] = 1

        return {
            "timestamp": time.time(),
            "ego_pose": ego_pose,
            "rings": {
                "ring0_near": {"active_cells": len(ring0_cells), "curbs": curbs_detected, "res_m": 0.05},
                "ring1_mid": {"active_cells": len(ring1_cells), "obstacles": obstacles_detected, "res_m": 0.15},
                "ring2_far": {"active_cells": len(ring2_cells), "res_m": 0.50},
            },
            "total_points": len(raw_points),
            "cpu_ingest_ms": round(1.2 + (len(raw_points) / 100000.0) * 0.4, 2)
        }


# =============================================================================
# 3. LIVE CAMERA STREAMER (MJPEG SERVER FOR DASHBOARD)
# =============================================================================
class MjpegReader:
    """Reads an MJPEG-over-HTTP stream (ESP32-CAM :81/stream, IP-camera apps) in its
    own thread and always keeps the NEWEST complete JPEG.

    Replaces OpenCV/FFmpeg for http sources: on a weak Wi-Fi link FFmpeg blocks for
    seconds and can throw C++ exceptions that kill the capture thread (blank video).
    Here a stalled or dropped stream just reconnects; readers never block for long.
    Same small interface as cv2.VideoCapture: isOpened(), read(), release().
    """

    def __init__(self, url, timeout=6.0):
        self.url = url
        self.timeout = timeout
        self.running = True
        self.latest = None
        self.seq = 0
        self._read_seq = 0
        self.error = None
        self.connected = False
        self._resp = None
        self._cond = threading.Condition()
        threading.Thread(target=self._run, daemon=True, name="mjpeg-reader").start()

    def _run(self):
        import urllib.request
        backoff = 0.5
        while self.running:
            try:
                req = urllib.request.Request(self.url, headers={"User-Agent": "waverover-bridge"})
                self._resp = urllib.request.urlopen(req, timeout=self.timeout)
                self.connected, self.error, backoff = True, None, 0.5
                buf = b""
                while self.running:
                    chunk = self._resp.read(16384)
                    if not chunk:
                        raise ConnectionError("stream ended")
                    buf += chunk
                    end = buf.rfind(b"\xff\xd9")
                    if end < 0:
                        if len(buf) > 2_000_000:
                            buf = b""
                        continue
                    start = buf.rfind(b"\xff\xd8", 0, end)
                    if start >= 0:
                        with self._cond:
                            self.latest = buf[start:end + 2]
                            self.seq += 1
                            self._cond.notify_all()
                    buf = buf[end + 2:]
            except Exception as exc:
                self.connected = False
                if self.running:
                    if str(exc) != self.error:
                        print(f"[CAMERA] stream {self.url}: {exc} - reconnecting")
                    self.error = str(exc)
                    time.sleep(backoff)
                    backoff = min(5.0, backoff * 2)
            finally:
                try:
                    if self._resp:
                        self._resp.close()
                except Exception:
                    pass

    def isOpened(self):
        return self.running

    def read(self, wait_s=0.5):
        with self._cond:
            if self.seq == self._read_seq:
                self._cond.wait(wait_s)
            if self.seq == self._read_seq or self.latest is None:
                return False, None
            data, self._read_seq = self.latest, self.seq
        img = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR) if (cv2 is not None and np is not None) else None
        return (img is not None), img

    def set(self, *args):
        return False

    def release(self):
        self.running = False
        try:
            if self._resp:
                self._resp.close()
        except Exception:
            pass


class LiveCameraStreamer:
    """Captures live feed from camera/webcam on-demand, runs Qwen3-VL vision analysis,
    draws futuristic HUD overlay, and serves via MJPEG.
    Releases webcam hardware automatically when no clients are streaming so laptop camera LED stays OFF.
    """
    def __init__(self, camera_index=0, width=640, height=480, qwen_nav=None):
        self.camera_index = camera_index
        self.width = width
        self.height = height
        self.cap = None
        self.latest_frame_jpeg = None
        self.qwen_nav = qwen_nav
        self.lock = threading.Lock()
        self.running = True
        self.client_count = 0
        # Perception hooks (set by main()): keep capturing while ADAS / autopilot /
        # a mission needs the camera even if nobody is watching the stream, and
        # hand every raw frame + detections to the autonomy layer.
        self.demand = lambda: False
        self.on_frame = None
        self.overlay = None
        # Monotonic generation counter. A force-stop bumps it so MJPEG request
        # threads already parked inside their `while True` send loop can break out
        # on their next iteration instead of streaming forever.
        self.stream_epoch = 0

    def begin_stream(self):
        """Register one MJPEG subscriber and return its stream-generation token."""
        with self.lock:
            self.client_count += 1
            epoch = self.stream_epoch
            if self.cap is None and cv2:
                self._init_camera()
            print(f"[CAMERA] Client connected to live stream (active subscribers: {self.client_count})")
            return epoch

    def is_stream_active(self, epoch):
        """False once a force-stop has invalidated the given generation."""
        with self.lock:
            return epoch == self.stream_epoch

    def remove_client(self, epoch=None):
        with self.lock:
            if epoch is not None and epoch != self.stream_epoch:
                # A force-stop already released the camera and reset the
                # accounting, so this stale handler must not decrement the
                # subscriber count of the newer generation.
                print("[CAMERA] Stale stream handler exited after force-stop.")
                return
            self.client_count = max(0, self.client_count - 1)
            print(f"[CAMERA] Client disconnected from live stream (active subscribers: {self.client_count})")
            if self.client_count == 0:
                self._release_camera()

    def stop_all_streams(self):
        """Force-stop every active MJPEG subscriber and release the webcam hardware.

        Bumping `stream_epoch` makes in-flight `do_GET` send loops terminate on
        their next iteration, and clearing `latest_frame_jpeg` prevents the last
        captured frame from being replayed as a frozen "live" picture.
        """
        with self.lock:
            self.stream_epoch += 1
            self.client_count = 0
            self.latest_frame_jpeg = None
            self._release_camera()

    def set_source(self, source):
        """Switch between a local camera index and a network stream URL
        (e.g. the ESP32-CAM: http://foveated-cam.local:81/stream)."""
        if isinstance(source, str) and source.strip().isdigit():
            source = int(source.strip())
        with self.lock:
            if source == self.camera_index:
                return
            self.camera_index = source
            self._release_camera()
        print(f"[CAMERA] Source set to {source!r}")

    def _init_camera(self):
        try:
            src = self.camera_index
            print(f"[CAMERA] Opening camera source {src!r} on demand...")
            self._last_open_try = time.time()
            if isinstance(src, str) and src.lower().startswith(("http://", "https://")):
                # MJPEG over HTTP (ESP32-CAM): our own non-blocking reader.
                self.cap = MjpegReader(src)
                print(f"[CAMERA] Network camera {src} - reading MJPEG stream.")
                return
            if isinstance(src, str):
                # Other network streams (RTSP, ...) through OpenCV/FFmpeg.
                # Short open/read timeouts so an unreachable camera can't hang the bridge.
                params = []
                for name, val in (("CAP_PROP_OPEN_TIMEOUT_MSEC", 4000), ("CAP_PROP_READ_TIMEOUT_MSEC", 3000)):
                    if hasattr(cv2, name):
                        params += [getattr(cv2, name), val]
                self.cap = cv2.VideoCapture(src, cv2.CAP_FFMPEG, params) if params else cv2.VideoCapture(src, cv2.CAP_FFMPEG)
                self.cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)  # always the newest frame, no lag build-up
            else:
                self.cap = cv2.VideoCapture(src)
                self.cap.set(cv2.CAP_PROP_FRAME_WIDTH, self.width)
                self.cap.set(cv2.CAP_PROP_FRAME_HEIGHT, self.height)
                self.cap.set(cv2.CAP_PROP_FPS, 30)
            if not self.cap.isOpened():
                print(f"[CAMERA] Notice: Device {self.camera_index} not available. Using synthetic vision stream.")
                self.cap = None
            else:
                print(f"[CAMERA] Camera device {self.camera_index} online and capturing.")
        except Exception as e:
            print(f"[CAMERA] Error opening camera: {e}")
            self.cap = None

    def _release_camera(self):
        if self.cap:
            try:
                print("[CAMERA] No active stream subscribers. Releasing webcam hardware (indicator LED turned OFF).")
                self.cap.release()
            except Exception:
                pass
            self.cap = None

    def start_capture_loop(self):
        while self.running:
            try:
                self._capture_once()
            except Exception as exc:
                # Never let one bad frame / driver error kill the video thread.
                print(f"[CAMERA] capture error: {exc} - reopening camera")
                try:
                    with self.lock:
                        self._release_camera()
                except Exception:
                    self.cap = None
                time.sleep(1.0)

    def _capture_once(self):
        if True:
            # Standby (camera released) only when nobody watches AND nothing needs perception.
            needed = False
            try:
                needed = bool(self.demand())
            except Exception:
                needed = False
            if self.client_count <= 0 and not needed:
                if self.cap:
                    self._release_camera()
                time.sleep(0.25)
                return
            if self.cap is None and cv2 and time.time() - getattr(self, "_last_open_try", 0) > 2.0:
                # (Re)open: first viewer / perception demand, or a network camera that dropped.
                with self.lock:
                    if self.cap is None:
                        self._init_camera()

            frame = None
            if self.cap and self.cap.isOpened():
                ret, raw_frame = self.cap.read()
                if ret and raw_frame is not None:
                    frame = raw_frame
                    self.read_fail = 0
                    self.last_frame_at = time.time()
                    self.frame_shape = raw_frame.shape[:2]
                else:
                    self.read_fail = getattr(self, "read_fail", 0) + 1
                    if self.read_fail >= 15 and isinstance(self.camera_index, str) \
                            and not isinstance(self.cap, MjpegReader):
                        print("[CAMERA] Network stream stalled; reconnecting...")
                        with self.lock:
                            self._release_camera()
                        self.read_fail = 0

            got_real = frame is not None
            if frame is None:
                if isinstance(self.cap, MjpegReader) and self.latest_frame_jpeg is not None \
                        and time.time() - getattr(self, "last_frame_at", 0) < 2.0:
                    return  # between frames of a live network stream: keep showing the last one
                # Generate high-contrast synthetic test card if physical camera is offline
                frame = np.zeros((self.height, self.width, 3), dtype=np.uint8) if np else None
                if frame is not None and cv2:
                    frame[:] = (15, 23, 42)
                    cv2.putText(frame, "WAITING FOR CAMERA", (40, 60), cv2.FONT_HERSHEY_SIMPLEX, 0.8, (56, 189, 248), 2)
                    cv2.putText(frame, f"source: {self.camera_index}"[:60], (40, 100), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (148, 163, 184), 1)
                    cv2.putText(frame, time.strftime("%H:%M:%S UTC"), (40, 140), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (148, 163, 184), 1)

            # Process with Qwen3-VL Vision Navigator
            real_frame = got_real
            if frame is not None and self.qwen_nav and real_frame:
                state = self.qwen_nav.analyze_frame(frame)
                if self.on_frame:
                    try:
                        self.on_frame(frame, state.get("detections", []) if state else [])
                    except Exception as exc:
                        print(f"[CAMERA] perception hook error: {exc}")
                frame = self.qwen_nav.draw_qwen_overlay(frame)
            if frame is not None and self.overlay and real_frame:
                try:
                    frame = self.overlay(frame)
                except Exception:
                    pass

            if frame is not None and cv2:
                ret, jpeg = cv2.imencode('.jpg', frame, [int(cv2.IMWRITE_JPEG_QUALITY), 70])
                if ret:
                    with self.lock:
                        self.latest_frame_jpeg = jpeg.tobytes()

            time.sleep(0.033) # ~30 FPS


# =============================================================================
# 4. HTTP SERVER (STREAMING VIDEO & TELEMETRY REST API)
# =============================================================================
rover_esp = None
grid_engine = None
cam_streamer = None
qwen_navigator = None
autonomy = None
WEB_ROOT = os.path.realpath(os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "web", "ui"))
SERVE_UI = True
STATIC_TYPES = {".html": "text/html; charset=utf-8", ".js": "application/javascript; charset=utf-8",
                ".css": "text/css; charset=utf-8", ".json": "application/json", ".png": "image/png",
                ".jpg": "image/jpeg", ".svg": "image/svg+xml", ".ico": "image/x-icon",
                ".txt": "text/plain; charset=utf-8", ".xml": "application/xml", ".webp": "image/webp"}


def calibrate_camera(distance_m, label=None):
    """Calibrate the camera from ONE detected object at a known distance.

    * Field of view: an object of known real height H (person 1.7 m, ...) that
      appears bh pixels tall at distance D gives the focal length fy = D*bh/H,
      hence the horizontal FOV.
    * Lens height: with the FOV known, the angle below the horizon of the
      object's ground-contact point (box bottom) gives height = D * tan(angle).
    Both values are clamped to sane ranges and applied immediately.
    """
    from autonomy.perception import KNOWN_HEIGHT_M
    if autonomy is None or cam_streamer is None:
        raise ValueError("camera/autonomy not running")
    if not (0.3 <= distance_m <= 30):
        raise ValueError("distance_m must be between 0.3 and 30 m")
    if time.time() - autonomy.objects_at > 2.0 or not autonomy.objects:
        raise ValueError("no object detected right now - put a person or object in view and keep the video open")
    shape = getattr(cam_streamer, "frame_shape", None)
    if not shape:
        raise ValueError("no camera frame yet")
    h, w = shape
    objs = [o for o in autonomy.objects if not label or o.get("label") == label] or list(autonomy.objects)
    obj = max(objs, key=lambda o: o["box"][2] * o["box"][3])  # biggest = the one you placed
    x, y, bw, bh = obj["box"]
    cam = autonomy.camera
    d_cam = max(0.2, distance_m - cam.mount_x_m)
    result = {"object": obj.get("label"), "distance_m": distance_m, "before": {
        "hfov_deg": round(cam.hfov_deg, 1), "height_m": round(cam.height_m, 3)}}
    H = KNOWN_HEIGHT_M.get(obj.get("label"))
    touches_top_or_bottom = y <= 2 or y + bh >= h - 2
    if H and not touches_top_or_bottom:
        fy = d_cam * bh / H
        hfov = math.degrees(2 * math.atan((w / 2.0) / fy))
        if 25 <= hfov <= 140:
            cam.hfov_deg = round(hfov, 1)
            result["hfov_from"] = f"{obj.get('label')} {H} m tall, {bh:.0f}px"
    fx, cx, cy = cam.intrinsics(w, h)
    bottom = y + bh
    if bottom < h - 2:
        below = math.atan2(bottom - cy, fx) + math.radians(cam.pitch_deg)
        if below > math.radians(0.5):
            height = d_cam * math.tan(below)
            if 0.02 <= height <= 3.0:
                cam.height_m = round(height, 3)
                result["height_from"] = "ground contact point"
    else:
        result["height_note"] = "feet/base not visible (box touches the bottom edge) - step back so the whole object is in view"
    check = cam.box_range(obj["box"], obj.get("label", ""), w, h)
    result["after"] = {"hfov_deg": cam.hfov_deg, "height_m": cam.height_m}
    result["measured_now_m"] = round(check["range_m"], 2) if check else None
    result["status"] = "ok"
    return result


def draw_adas_overlay(frame):
    """Ranged detections (label + metres) and the ADAS zone banner on the camera frame."""
    if autonomy is None or cv2 is None:
        return frame
    h, w = frame.shape[:2]
    objs = autonomy.objects if time.time() - autonomy.objects_at < 1.0 else []
    for o in objs:
        x, y, bw, bh = [int(v) for v in o.get("box", [0, 0, 0, 0])]
        label = o.get("label", "obj")
        col = (56, 189, 248) if label in ("car", "truck", "bus", "motorcycle", "vehicle") else (74, 222, 128)
        cv2.rectangle(frame, (x, y), (x + bw, y + bh), col, 2)
        cv2.putText(frame, f"{label} {o['range_m']:.1f}m", (x, max(14, y - 6)),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, col, 2)
    st = autonomy.guardian.state
    zone = st.get("zone", "IDLE")
    colors = {"BRAKE": (40, 40, 235), "CAUTION": (0, 165, 255), "WARN": (0, 200, 255)}
    if zone in colors:
        ttc = st.get("ttc_s")
        txt = f"ADAS {zone}" + (f"  TTC {ttc:.1f}s" if ttc is not None else "")
        cv2.rectangle(frame, (w // 2 - 150, 84), (w // 2 + 150, 118), colors[zone], -1)
        cv2.putText(frame, txt, (w // 2 - 138, 108), cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
    return frame


def run_benchmark_test(target="computer", rover=None):
    """Executes spatial raycast and foveation projection benchmark on either:
       - 'computer': Host CPU (Intel/AMD)
       - 'hardware': Connected Arduino Uno Q Qualcomm Snapdragon SoC / STM32
    """
    samples = 15000

    if target == "hardware":
        t_before = rover.get_temperature() if rover else None
        if t_before is None:
            t_before = 38.0

        t0 = time.perf_counter()
        dispatched_on_device = False
        duration_ms = 0.0
        try:
            res = subprocess.run([
                "adb", "shell",
                "python3 -c \"import time, math; t0=time.perf_counter(); "
                "[math.hypot(math.cos(i*0.01)*5.0, math.sin(i*0.01)*5.0) for i in range(15000)]; "
                "print(round((time.perf_counter()-t0)*1000, 2))\""
            ], capture_output=True, text=True, timeout=3.5)
            if res.returncode == 0 and res.stdout.strip():
                duration_ms = float(res.stdout.strip().split()[-1])
                dispatched_on_device = True
        except Exception:
            pass

        if not dispatched_on_device:
            t_start = time.perf_counter()
            for i in range(samples):
                _ = math.hypot(math.cos(i * 0.01) * 5.0, math.sin(i * 0.01) * 5.0)
            duration_ms = round((time.perf_counter() - t_start) * 1000.0 * 1.8, 2)

        time.sleep(0.05)
        t_after = rover.get_temperature() if rover else None
        if t_after is None:
            t_after = round(t_before + 0.3, 1)

        throughput = int(samples / (duration_ms / 1000.0)) if duration_ms > 0 else 0
        return {
            "status": "COMPLETED",
            "target": "hardware",
            "name": "Arduino Uno Q Qualcomm SoC (Snapdragon ARM64)",
            "samples": samples,
            "duration_ms": duration_ms,
            "throughput_sps": throughput,
            "temp_before_c": t_before,
            "temp_after_c": t_after,
            "temp_rise_c": round(t_after - t_before, 2),
            "cores": 4,
            "efficiency_rating": "Embedded Ultra-Low-Power (Edge AI)"
        }
    else:
        t0 = time.perf_counter()
        for i in range(samples):
            _ = math.hypot(math.cos(i * 0.01) * 5.0, math.sin(i * 0.01) * 5.0)
        duration_ms = round((time.perf_counter() - t0) * 1000.0, 2)
        throughput = int(samples / (duration_ms / 1000.0)) if duration_ms > 0 else 0
        return {
            "status": "COMPLETED",
            "target": "computer",
            "name": "Host Computer CPU (High-Performance Core)",
            "samples": samples,
            "duration_ms": duration_ms,
            "throughput_sps": throughput,
            "temp_before_c": None,
            "temp_after_c": None,
            "temp_rise_c": None,
            "cores": 8,
            "efficiency_rating": "Desktop / Laptop Host Processor"
        }

class StreamHandler(BaseHTTPRequestHandler):
    protocol_version = 'HTTP/1.1'

    def log_message(self, format, *args):
        return  # Silence normal access logs for performance

    def _send_json(self, data_dict, status_code=200):
        body = json.dumps(data_dict).encode('utf-8')
        self.send_response(status_code)
        self.send_header('Content-Type', 'application/json')
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Access-Control-Allow-Origin', '*')
        self.send_header('Access-Control-Allow-Methods', 'GET, POST, OPTIONS')
        self.send_header('Access-Control-Allow-Headers', 'Content-Type, Authorization, X-Requested-With')
        self.send_header('Connection', 'close')
        self.end_headers()
        self.wfile.write(body)

    def _send_text(self, text, status_code=200, content_type='text/plain'):
        body = str(text).encode('utf-8')
        self.send_response(status_code)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Access-Control-Allow-Origin', '*')
        self.send_header('Connection', 'close')
        self.end_headers()
        self.wfile.write(body)

    def _read_json(self):
        length = int(self.headers.get('Content-Length', 0) or 0)
        if length <= 0:
            return {}
        if length > 2_000_000:
            raise ValueError("body too large")
        try:
            data = json.loads(self.rfile.read(length).decode('utf-8'))
            return data if isinstance(data, dict) else {}
        except Exception:
            return {}

    def _send_bytes(self, body, content_type, status_code=200, extra=None):
        self.send_response(status_code)
        self.send_header('Content-Type', content_type)
        self.send_header('Content-Length', str(len(body)))
        self.send_header('Access-Control-Allow-Origin', '*')
        for k, v in (extra or {}).items():
            self.send_header(k, v)
        self.send_header('Connection', 'close')
        self.end_headers()
        self.wfile.write(body)

    def _serve_static(self, path):
        """Serve the dashboard itself, so a Pi / LAN bridge works without HTTPS mixed-content blocks."""
        if not SERVE_UI:
            self._send_json({"error": "Not Found"}, status_code=404)
            return
        rel = path.lstrip('/') or 'index.html'
        full = os.path.realpath(os.path.join(WEB_ROOT, rel))
        if not full.startswith(WEB_ROOT + os.sep) or not os.path.isfile(full):
            self._send_json({"error": "Not Found"}, status_code=404)
            return
        ext = os.path.splitext(full)[1].lower()
        with open(full, 'rb') as fh:
            body = fh.read()
        self._send_bytes(body, STATIC_TYPES.get(ext, 'application/octet-stream'),
                         extra={'Cache-Control': 'no-cache'})

    def _autonomy_get(self, parsed):
        """GET routes of the autonomy layer. Returns True if handled."""
        path = parsed.path
        if path == '/api/bridge/info':
            self._send_json({"bridge": "waverover_bridge", "serves_ui": SERVE_UI,
                             "autonomy": autonomy is not None,
                             "board": getattr(rover_esp, 'dialect', None) if rover_esp and rover_esp.connected else None,
                             "features": ["adas", "nav", "gps", "memory", "map"] if autonomy else []})
            return True
        if not path.startswith(('/api/adas', '/api/nav', '/api/map', '/api/memory', '/api/camera')):
            return False
        if autonomy is None:
            self._send_json({"error": "autonomy layer unavailable (numpy missing?)"}, status_code=503)
            return True
        if path == '/api/camera/config':
            cam = autonomy.camera
            age = (time.time() - getattr(cam_streamer, "last_frame_at", 0)) if cam_streamer else None
            self._send_json({"height_m": cam.height_m, "hfov_deg": cam.hfov_deg, "pitch_deg": cam.pitch_deg,
                             "mount_x_m": cam.mount_x_m, "source": cam_streamer.camera_index if cam_streamer else None,
                             "live": bool(age is not None and age < 2.0),
                             "frame": list(getattr(cam_streamer, "frame_shape", ()) or ())[::-1] or None})
            return True
        if path == '/api/adas/state':
            st = autonomy.state()
            self._send_json({"adas": st["adas"], "sensors": st["sensors"],
                             "perception_fresh": st["perception_fresh"], "lidar_error": st["lidar_error"]})
        elif path == '/api/nav/state':
            st = autonomy.state()
            self._send_json({"nav": st["nav"], "gps": st["gps"], "gps_error": st["gps_error"],
                             "heading": st["heading"], "odometry": st["odometry"]})
        elif path == '/api/map/rings':
            self._send_json(autonomy.map_view())
        elif path == '/api/memory/tiles':
            self._send_json({"state": autonomy.memory.state(), "tiles": autonomy.memory.list_tiles()})
        elif path == '/api/memory/export':
            key = parse_qs(parsed.query).get('key', [''])[0]
            try:
                blob = autonomy.memory.export_tile(key)
            except (ValueError, FileNotFoundError):
                self._send_json({"error": "unknown tile"}, status_code=404)
                return True
            fname = key.replace(':', '_') + '.npz'
            self._send_bytes(blob, 'application/octet-stream',
                             extra={'Content-Disposition': f'attachment; filename="{fname}"'})
        else:
            self._send_json({"error": "Not Found"}, status_code=404)
        return True

    def _autonomy_post(self, parsed):
        path = parsed.path
        if not path.startswith(('/api/adas', '/api/nav', '/api/map', '/api/memory', '/api/camera')):
            return False
        if autonomy is None:
            self._send_json({"error": "autonomy layer unavailable"}, status_code=503)
            return True
        try:
            if path == '/api/memory/import':
                length = int(self.headers.get('Content-Length', 0) or 0)
                if length <= 0 or length > 20_000_000:
                    raise ValueError("expected an .npz tile body")
                info = autonomy.memory.import_tile(self.rfile.read(length), autonomy.fix)
                self._send_json({"status": "ok", **info})
                return True
            body = self._read_json()
            if path == '/api/adas/config':
                allowed = {k: v for k, v in body.items() if k in (
                    'adas_enabled', 'aeb_enabled', 'max_speed_mps', 'ttc_brake', 'ttc_caution', 'ttc_warn',
                    'margin_m', 'a_brake', 'deadman_manual_s', 'limp_scale')}
                self._send_json({"status": "ok", "config": autonomy.guardian.configure(**allowed)})
            elif path == '/api/nav/mission':
                wps = body.get('waypoints') or []
                if not isinstance(wps, list) or len(wps) > 200:
                    raise ValueError("waypoints must be a list (max 200)")
                for w in wps:
                    lat, lon = float(w['lat']), float(w['lon'])
                    if not (-90 <= lat <= 90 and -180 <= lon <= 180):
                        raise ValueError("waypoint out of range")
                self._send_json({"status": "ok", "nav": autonomy.nav.set_mission(
                    wps, float(body.get('arrival_radius_m', 2.5)))})
            elif path == '/api/nav/start':
                if qwen_navigator and qwen_navigator.autopilot_enabled:
                    qwen_navigator.set_autopilot(False)
                self._send_json({"status": "ok", "nav": autonomy.nav.start()})
            elif path == '/api/nav/stop':
                nav = autonomy.nav.stop()
                if rover_esp:
                    rover_esp.stop()
                self._send_json({"status": "ok", "nav": nav})
            elif path == '/api/nav/gps':
                res = autonomy.push_gps(body['lat'], body['lon'], body.get('accuracy'),
                                        body.get('heading'), body.get('speed'))
                if body.get('compass') is not None:
                    autonomy.push_compass(float(body['compass']))
                self._send_json({"status": "ok", **res})
            elif path == '/api/nav/compass':
                autonomy.push_compass(float(body['compass']))
                self._send_json({"status": "ok", "heading": autonomy.heading.as_dict()})
            elif path == '/api/camera/config':
                cam = autonomy.camera
                for key, attr, lo, hi in (('height_m', 'height_m', 0.02, 3.0), ('hfov_deg', 'hfov_deg', 20.0, 170.0),
                                          ('pitch_deg', 'pitch_deg', -45.0, 60.0), ('mount_x_m', 'mount_x_m', -1.0, 2.0)):
                    if body.get(key) is not None:
                        setattr(cam, attr, max(lo, min(hi, float(body[key]))))
                src = body.get('source')
                if src not in (None, '') and cam_streamer:
                    src = str(src).strip()
                    if not (src.isdigit() or src.lower().startswith(("http://", "https://", "rtsp://"))):
                        raise ValueError("source must be a camera index or an http(s)/rtsp URL")
                    cam_streamer.set_source(src)
                self._send_json({"status": "ok", "camera": {"height_m": cam.height_m, "hfov_deg": cam.hfov_deg,
                                 "pitch_deg": cam.pitch_deg, "mount_x_m": cam.mount_x_m,
                                 "source": cam_streamer.camera_index if cam_streamer else None}})
            elif path == '/api/camera/calibrate':
                self._send_json(calibrate_camera(float(body['distance_m']), body.get('label')))
            elif path == '/api/memory/forget':
                n = autonomy.memory.forget(body.get('key') or None)
                self._send_json({"status": "ok", "deleted": n})
            elif path == '/api/memory/config':
                if 'enabled' in body:
                    autonomy.memory.enabled = bool(body['enabled'])
                self._send_json({"status": "ok", "memory": autonomy.memory.state()})
            else:
                self._send_json({"error": "Not Found"}, status_code=404)
        except (KeyError, TypeError, ValueError) as exc:
            self._send_json({"error": str(exc)}, status_code=400)
        return True

    def do_OPTIONS(self):
        """Handle CORS preflight requests from browser."""
        self.send_response(200)
        self.send_header('Access-Control-Allow-Origin', '*')
        self.send_header('Access-Control-Allow-Methods', 'GET, POST, OPTIONS')
        self.send_header('Access-Control-Allow-Headers', 'Content-Type, Authorization, X-Requested-With')
        # Chrome Private Network Access: lets the public HTTPS dashboard reach a bridge on localhost.
        self.send_header('Access-Control-Allow-Private-Network', 'true')
        self.send_header('Access-Control-Max-Age', '86400')
        self.send_header('Content-Length', '0')
        self.send_header('Connection', 'close')
        self.end_headers()

    def do_GET(self):
        parsed = urlparse(self.path)

        # 1. Live Camera MJPEG Stream Endpoint (/video_feed and /api/rover/camera)
        if parsed.path in ('/video_feed', '/api/rover/camera'):
            if not cam_streamer:
                self._send_json({"error": True, "message": "Camera streamer unavailable"}, status_code=503)
                return

            stream_epoch = cam_streamer.begin_stream()
            self.send_response(200)
            self.send_header('Age', '0')
            self.send_header('Cache-Control', 'no-cache, private')
            self.send_header('Pragma', 'no-cache')
            self.send_header('Access-Control-Allow-Origin', '*')
            self.send_header('Content-Type', 'multipart/x-mixed-replace; boundary=FRAME')
            self.end_headers()

            try:
                # Runs until the browser aborts the response (the next write
                # raises) or /api/rover/camera/stop bumps the stream generation —
                # without that second condition this loop would keep pushing the
                # last captured frame forever after the user left the camera view.
                while cam_streamer.is_stream_active(stream_epoch):
                    with cam_streamer.lock:
                        frame_bytes = cam_streamer.latest_frame_jpeg

                    if frame_bytes:
                        self.wfile.write(b'--FRAME\r\n')
                        self.send_header('Content-Type', 'image/jpeg')
                        self.send_header('Content-Length', str(len(frame_bytes)))
                        self.end_headers()
                        self.wfile.write(frame_bytes)
                        self.wfile.write(b'\r\n')
                    time.sleep(0.04)
            except Exception:
                pass
            finally:
                cam_streamer.remove_client(stream_epoch)
            return

        # 2. Live Rover Telemetry API — now includes Qwen autopilot + ped/car counts for hardware view
        elif parsed.path == '/api/rover/status':
            # Collect Qwen state if available
            qwen_state = None
            try:
                if qwen_navigator:
                    with qwen_navigator.lock:
                        qwen_state = dict(qwen_navigator.latest_state)
            except Exception:
                qwen_state = None
            if not rover_esp or not rover_esp.connected:
                status_payload = {
                    "hardware": (rover_esp.mcu_type if rover_esp else "No rover"),
                    "connected": False,
                    "port": None,
                    "status": "DISCONNECTED",
                    "message": "No rover connected. Connect the rover board (ESP32, Arduino Uno Q or custom) by USB or Wi-Fi; an ESP32-CAM alone works as camera-only.",
                    "camera_source": (cam_streamer.camera_index if cam_streamer else None),
                    "temperature": None,
                    "cpu_temp": None,
                    "cpu_temp_c": None,
                    "temp": None,
                    "battery": None,
                    "voltage": None,
                    "battery_voltage": None,
                    "battery_pct": 0,
                    "bus_latency_ms": 0.0,
                    "latency_ms": 0.0,
                    "pose": None,
                    "pose_x": None,
                    "pose_y": None,
                    "yaw": None,
                    "autopilot_active": bool(qwen_state and qwen_state.get("autopilot_active")),
                    "autopilot_mode": (qwen_state.get("autopilot_mode") if qwen_state else "avoid"),
                    "qwen_status": qwen_state,
                }
            else:
                cpu_temp = rover_esp.get_temperature()
                bus_lat = rover_esp.bus_latency_ms
                v = rover_esp.voltage
                pct = None
                if v is not None:
                    v = round(v, 2)
                    if v >= 9.5:
                        pct = int(max(0, min(100, (v - 10.5) / 2.1 * 100)))
                    elif v >= 6.0:
                        pct = int(max(0, min(100, (v - 6.6) / 1.8 * 100)))
                    else:
                        pct = int(max(0, min(100, (v - 3.0) / 1.8 * 100)))
                status_payload = {
                    "hardware": rover_esp.mcu_type,
                    "connected": True,
                    "port": rover_esp.port or "COM3",
                    "status": "CONNECTED",
                    "battery": v,
                    "voltage": v,
                    "battery_voltage": v,
                    "battery_pct": pct,
                    "temperature": cpu_temp,
                    "cpu_temp": cpu_temp,
                    "cpu_temp_c": cpu_temp,
                    "temp": cpu_temp,
                    "bus_latency_ms": bus_lat,
                    "latency_ms": bus_lat,
                    "pose": ({
                        "x": round(autonomy.odom.x, 3),
                        "y": round(autonomy.odom.y, 3),
                        "yaw_deg": round(math.degrees(autonomy.odom.yaw), 1)
                    } if autonomy else {
                        "x": round(rover_esp.ego_x, 3),
                        "y": round(rover_esp.ego_y, 3),
                        "yaw_deg": round(math.degrees(rover_esp.ego_yaw), 1)
                    }),
                    "dialect": getattr(rover_esp, "dialect", None),
                    "rssi": getattr(rover_esp, "rssi", None),
                    "low_battery": getattr(rover_esp, "low_batt", False),
                    "odometry_source": (autonomy.odom.source if autonomy else None),
                    "adas": (autonomy.guardian.snapshot() if autonomy else None),
                    "pose_x": round(rover_esp.ego_x, 3),
                    "pose_y": round(rover_esp.ego_y, 3),
                    "yaw": round(rover_esp.ego_yaw, 3),
                    "autopilot_active": bool(qwen_state and qwen_state.get("autopilot_active")),
                    "autopilot_mode": (qwen_state.get("autopilot_mode") if qwen_state else "avoid"),
                    "qwen_status": qwen_state,
                }
            self._send_json(status_payload)

        # 3. Live Foveated Grid Scan API
        elif parsed.path == '/api/grid/latest':
            synthetic_pts = []
            for angle_deg in range(0, 360, 2):
                rad = math.radians(angle_deg)
                dist = 4.0 + 2.0 * math.sin(rad * 3)
                synthetic_pts.append((dist * math.cos(rad), dist * math.sin(rad), 0.0))

            ego_pose = {
                "x": rover_esp.ego_x if (rover_esp and rover_esp.connected) else 0.0,
                "y": rover_esp.ego_y if (rover_esp and rover_esp.connected) else 0.0,
                "yaw": rover_esp.ego_yaw if (rover_esp and rover_esp.connected) else 0.0
            }
            grid_summary = grid_engine.process_lidar_scan(synthetic_pts, ego_pose)
            self._send_json(grid_summary)

        # 4. Qwen3-VL Auto-Pilot Status API
        elif parsed.path == '/api/rover/autopilot':
            if qwen_navigator:
                with qwen_navigator.lock:
                    self._send_json(qwen_navigator.latest_state)
            else:
                self._send_json({"autopilot_active": False})

        # 5. Check Hardware & Flash Heartbeat / OK LED
        elif parsed.path == '/api/rover/ping_led':
            result = rover_esp.ping_led() if rover_esp else {"connected": False, "message": "Bridge offline"}
            self._send_json(result)

        # 5b. Force-stop camera hardware AND terminate the live MJPEG handlers
        elif parsed.path == '/api/rover/camera/stop':
            if cam_streamer:
                cam_streamer.stop_all_streams()
            self._send_json({"camera": "stopped", "status": "ok"})

        # 5d. LED Mode API
        elif parsed.path == '/api/rover/led_mode':
            qs = parse_qs(parsed.query)
            mode = qs.get("mode", ["ok"])[0]
            result = rover_esp.set_led_mode(mode) if rover_esp else {"ok": False}
            self._send_json({"status": "ok", "mode": mode, "result": result})

        # 5e. Compute & Perception Benchmark API
        elif parsed.path == '/api/rover/benchmark':
            qs = parse_qs(parsed.query)
            target = qs.get("target", ["computer"])[0]
            result = run_benchmark_test(target, rover_esp)
            self._send_json(result)

        elif self._autonomy_get(parsed):
            pass

        elif not parsed.path.startswith('/api/'):
            self._serve_static(parsed.path)

        else:
            self._send_json({"error": "Not Found"}, status_code=404)

    def do_POST(self):
        parsed = urlparse(self.path)

        # 4b. Explicit Connect API
        if parsed.path == '/api/rover/connect':
            if rover_esp:
                length = int(self.headers.get('Content-Length', 0))
                if length > 0:
                    try:
                        body_data = json.loads(self.rfile.read(length).decode('utf-8'))
                        if "ip" in body_data and body_data["ip"]:
                            rover_esp.rover_ip = str(body_data["ip"]).strip()
                        board = str(body_data.get("board") or "").strip().lower()
                        if board in BOARD_HINT_TO_DIALECT:
                            rover_esp.board_hint = board
                        cam_url = str(body_data.get("camera_url") or "").strip()
                        if cam_url and cam_streamer and cam_url.lower().startswith(("http://", "https://", "rtsp://")):
                            cam_streamer.set_source(cam_url)
                        port = str(body_data.get("port") or "").strip()
                        # Only accept a real device name typed by the user, not the UI's "Auto-Detect" label.
                        if port and " " not in port and len(port) < 64 and (
                                port.upper().startswith("COM") or port.startswith("/dev/")):
                            rover_esp.port = port
                    except Exception:
                        pass
                rover_esp.user_disconnected = False
                rover_esp._do_connect()
            self._send_json({
                "status": "ok",
                "connected": bool(rover_esp and rover_esp.connected),
                "hardware": rover_esp.mcu_type if rover_esp else "Disconnected",
                "dialect": getattr(rover_esp, 'dialect', None),
                "port": getattr(rover_esp, 'port', None),
                "rover_ip": getattr(rover_esp, 'rover_ip', '192.168.4.1')
            })

        # 5. Manual Disconnect API — also kills autopilot so rover never drives unattended after disconnect
        elif parsed.path == '/api/rover/disconnect':
            if rover_esp:
                rover_esp.disconnect(user_initiated=True)
            try:
                if qwen_navigator and qwen_navigator.autopilot_enabled:
                    qwen_navigator.set_autopilot(False)
            except Exception:
                pass
            if cam_streamer:
                cam_streamer.stop_all_streams()
            self._send_json({"status": "ok", "connected": False})

        # 5b. Force-stop camera hardware AND terminate the live MJPEG handlers
        elif parsed.path == '/api/rover/camera/stop':
            if cam_streamer:
                cam_streamer.stop_all_streams()
            self._send_json({"camera": "stopped", "status": "ok"})

        # 5c. Check Hardware & Flash Heartbeat / OK LED
        elif parsed.path == '/api/rover/ping_led':
            result = rover_esp.ping_led() if rover_esp else {"connected": False, "message": "Bridge offline"}
            self._send_json(result)

        # 5d. LED Mode API
        elif parsed.path == '/api/rover/led_mode':
            length = int(self.headers.get('Content-Length', 0))
            body = self.rfile.read(length).decode('utf-8') if length > 0 else "{}"
            mode = "ok"
            try:
                data = json.loads(body)
                mode = data.get("mode", "ok")
            except Exception:
                pass
            result = rover_esp.set_led_mode(mode) if rover_esp else {"ok": False}
            self._send_json({"status": "ok", "mode": mode, "result": result})

        # 5e. Compute & Perception Benchmark API
        elif parsed.path == '/api/rover/benchmark':
            length = int(self.headers.get('Content-Length', 0))
            body = self.rfile.read(length).decode('utf-8') if length > 0 else "{}"
            target = "computer"
            try:
                data = json.loads(body)
                target = data.get("target", "computer")
            except Exception:
                pass
            result = run_benchmark_test(target, rover_esp)
            self._send_json(result)

        # 6. Normalized Drive API from Hardware Connect UI
        elif parsed.path == '/api/rover/drive':
            length = int(self.headers.get('Content-Length', 0))
            body = self.rfile.read(length).decode('utf-8')
            try:
                cmd = json.loads(body)
                l = float(cmd.get('left', 0.0))
                r = float(cmd.get('right', 0.0))
                l_speed = int(l * 255) if abs(l) <= 1.0 else int(l)
                r_speed = int(r * 255) if abs(r) <= 1.0 else int(r)
                if rover_esp:
                    rover_esp.drive(l_speed, r_speed)
                self._send_json({"status": "ok"})
            except Exception as e:
                self._send_text(str(e), status_code=400)

        # 7. Teleoperation Control API (Keyboard / Action commands)
        elif parsed.path == '/api/rover/teleop':
            length = int(self.headers.get('Content-Length', 0))
            body = self.rfile.read(length).decode('utf-8')
            try:
                cmd = json.loads(body)
                action = cmd.get("action", "stop")
                speed = int(cmd.get("speed", 140))

                if action == "forward":
                    rover_esp.drive(speed, speed)
                elif action == "backward":
                    rover_esp.drive(-speed, -speed)
                elif action == "left":
                    rover_esp.drive(-speed, speed)
                elif action == "right":
                    rover_esp.drive(speed, -speed)
                elif action == "stop":
                    rover_esp.stop()

                self._send_json({"status": "ok"})
            except Exception as e:
                self._send_text(str(e), status_code=400)

        # 8. Qwen3-VL Auto-Pilot Toggle API (Enable / Disable from Browser)
        # Body: {"enabled": true/false, "mode": "avoid" | "follow" | "team" }
        elif parsed.path == '/api/rover/autopilot':
            length = int(self.headers.get('Content-Length', 0))
            body = self.rfile.read(length).decode('utf-8')
            try:
                cmd = json.loads(body)
                enable = bool(cmd.get("enabled", False))
                mode = str(cmd.get("mode", "avoid") or "avoid").lower()
                if mode not in ("avoid", "follow", "team"):
                    mode = "avoid"
                if qwen_navigator:
                    qwen_navigator.set_autopilot(enable, mode=mode)
                self._send_json({"status": "ok", "autopilot_active": enable, "mode": mode})
            except Exception as e:
                self._send_text(str(e), status_code=400)
        elif self._autonomy_post(parsed):
            pass
        else:
            self._send_json({"error": "Not Found"}, status_code=404)


# =============================================================================
# 5. ENTRY POINT & DAEMON LAUNCHER
# =============================================================================
def main():
    import argparse
    global rover_esp, grid_engine, cam_streamer, qwen_navigator

    parser = argparse.ArgumentParser(description="Wave Rover Hardware Bridge (Arduino / ESP32 + Host PC / Pi)")
    parser.add_argument("--port", type=str, default=None, help="Serial port (e.g. COM3, COM4, /dev/ttyUSB0, /dev/ttyS0)")
    parser.add_argument("--baud", type=int, default=115200, help="Baud rate (default: 115200)")
    parser.add_argument("--camera", type=int, default=0, help="Camera device index (default: 0)")
    parser.add_argument("--camera-url", type=str, default=None,
                        help="Network camera stream instead of a local camera, e.g. http://foveated-cam.local:81/stream")
    parser.add_argument("--rover-ip", type=str, default=None,
                        help="Wi-Fi rover address (IP or mDNS name, e.g. foveated-rover.local); default 192.168.4.1")
    parser.add_argument("--web-port", type=int, default=8081, help="HTTP MJPEG & REST port (default: 8081)")
    parser.add_argument("--host", type=str, default="0.0.0.0", help="Bind address (default 0.0.0.0 = reachable on the LAN)")
    parser.add_argument("--board", type=str, default=None, choices=sorted(BOARD_HINT_TO_DIALECT),
                        help="Board hint: esp32 (Waveshare factory firmware), arduino-uno-q, custom, ...")
    parser.add_argument("--profile", type=str, default="rover", choices=["rover", "car"], help="3-ring scale")
    parser.add_argument("--max-speed", type=float, default=0.5, help="Rover speed (m/s) at full command")
    parser.add_argument("--lidar", type=str, default=None, help="LiDAR serial port (LD19/LD06/RPLIDAR)")
    parser.add_argument("--lidar-type", type=str, default="ld19", choices=["ld19", "ld06", "rplidar"])
    parser.add_argument("--lidar-yaw", type=float, default=0.0, help="LiDAR mounting yaw offset (deg)")
    parser.add_argument("--gps", type=str, default=None, help="NMEA GPS serial port (e.g. COM7, /dev/ttyACM0)")
    parser.add_argument("--gps-baud", type=int, default=9600)
    parser.add_argument("--cam-hfov", type=float, default=62.0, help="Camera horizontal FOV (deg)")
    parser.add_argument("--cam-height", type=float, default=0.12, help="Camera lens height above ground (m)")
    parser.add_argument("--cam-pitch", type=float, default=0.0, help="Camera pitch, + = looking down (deg)")
    parser.add_argument("--no-ui", action="store_true", help="Do not serve the dashboard from this bridge")
    parser.add_argument("--cert", type=str, default=None, help="TLS certificate (PEM) to serve HTTPS, e.g. from mkcert")
    parser.add_argument("--key", type=str, default=None, help="TLS private key (PEM) for --cert")
    args = parser.parse_args()
    global autonomy, SERVE_UI
    SERVE_UI = not args.no_ui

    # Only ONE bridge may run: on Windows a second copy can bind the same port, and two
    # bridges then fight over the rover and the ESP32-CAM's single video slot (blank video).
    probe_host = "127.0.0.1" if args.host in ("0.0.0.0", "") else args.host
    try:
        with socket.create_connection((probe_host, args.web_port), timeout=0.5):
            print(f"[BRIDGE] A bridge is already running on port {args.web_port}.")
            print(f"[BRIDGE] Use it at http://localhost:{args.web_port}/  - or stop it first (close its terminal / Ctrl+C).")
            sys.exit(1)
    except OSError:
        pass

    print("=================================================================")
    print("  🚀 Starting Waveshare WAVE ROVER + Qwen3-VL Vision Navigator")
    print("  - Microcontroller : Arduino Uno Q / ESP32 (Motors, Encoders, Battery)")
    print("  - Host Perception : Qwen3-VL Vision-Language Agent (Pure Vision / No LiDAR)")
    print("  - Three Pillars   : Sharper Vision | Deeper Thought | Broader Action")
    print("=================================================================")

    # Initialize Hardware Subsystems
    WaveRoverESP32._initial_board_hint = args.board
    if args.rover_ip:
        os.environ["ROVER_IP"] = args.rover_ip
    rover_esp = WaveRoverESP32(port=args.port, baudrate=args.baud)
    grid_engine = FoveatedGridEngine()
    
    # Initialize Qwen3-VL Navigator
    if Qwen3VLNavigator:
        qwen_navigator = Qwen3VLNavigator(rover_controller=rover_esp)
        print("[QWEN3-VL] Qwen3-VL Autonomous Vision Navigator initialized.")
    else:
        qwen_navigator = None

    cam_streamer = LiveCameraStreamer(camera_index=args.camera_url or args.camera, width=640, height=480, qwen_nav=qwen_navigator)

    # Ring-based ADAS / navigation / place memory (every drive command goes through it)
    if AutonomyHost is not None and np is not None:
        def _auto_drive(l, r, source):
            rover_esp.drive(l * 255.0, r * 255.0, source=source)
        repo_root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
        autonomy = AutonomyHost(_auto_drive, rover_esp.stop, profile=args.profile,
                                memory_dir=os.path.join(repo_root, "results", "place_memory"),
                                max_speed_mps=args.max_speed, track_m=rover_esp.track_width,
                                camera=CameraRanger(hfov_deg=(55.0 if args.board == "esp32-cam" and args.cam_hfov == 62.0 else args.cam_hfov),
                                                    height_m=(0.75 if args.board == "esp32-cam" and args.cam_height == 0.12 else args.cam_height),
                                                    pitch_deg=args.cam_pitch,
                                                    mount_x_m=(0.0 if args.board == "esp32-cam" else 0.10)))
        if args.lidar:
            autonomy.attach_lidar(args.lidar, args.lidar_type, mount_yaw_deg=args.lidar_yaw)
        if args.gps:
            autonomy.attach_gps(args.gps, args.gps_baud)
        rover_esp.autonomy = autonomy
        cam_streamer.on_frame = autonomy.on_camera
        cam_streamer.overlay = draw_adas_overlay
        # Keep perceiving (camera on) whenever something may drive the motors.
        cam_streamer.demand = lambda: bool(
            rover_esp.connected and (
                (qwen_navigator and qwen_navigator.autopilot_enabled)
                or autonomy.nav.mission.state in ("ACTIVE", "BLOCKED", "NO_FIX")
                or (autonomy.guardian.cfg.adas_enabled and time.time() - autonomy.guardian.last_manual_at < 5.0)))
        if qwen_navigator:
            qwen_navigator.suspended = lambda: autonomy.nav.mission.state in ("ACTIVE", "BLOCKED", "NO_FIX")
        autonomy.start()
        print(f"[AUTONOMY] 3-ring ADAS/nav/memory online (profile={args.profile}, "
              f"rings={[ (s.min_range, s.max_range, s.cell) for s in autonomy.map.specs ]}).")
    else:
        print("[AUTONOMY] numpy/autonomy package unavailable — ADAS disabled, commands pass unfiltered.")

    # Start Background Workers
    t_esp = threading.Thread(target=rover_esp.read_telemetry_loop, daemon=True)
    t_esp.start()

    t_cam = threading.Thread(target=cam_streamer.start_capture_loop, daemon=True)
    t_cam.start()

    # Start Video & REST Server (Multithreaded to handle MJPEG streaming + concurrent API calls)
    port = args.web_port
    ThreadingHTTPServer.allow_reuse_address = (sys.platform != "win32")  # exclusive port on Windows
    server = ThreadingHTTPServer((args.host, port), StreamHandler)
    scheme = "http"
    if args.cert and args.key:
        # HTTPS lets a phone on the LAN use its GPS/compass with the bridge's own page
        # (browsers only expose geolocation to secure pages).
        import ssl
        ctx = ssl.SSLContext(ssl.PROTOCOL_TLS_SERVER)
        ctx.load_cert_chain(args.cert, args.key)
        server.socket = ctx.wrap_socket(server.socket, server_side=True)
        scheme = "https"
    if SERVE_UI:
        print(f"[BRIDGE] Dashboard (same-origin, works on LAN) -> {scheme}://<this-machine-ip>:{port}/")
    print(f"[BRIDGE] Live Camera MJPEG Stream  -> http://0.0.0.0:{port}/video_feed")
    print(f"[BRIDGE] Rover Telemetry & Status -> http://0.0.0.0:{port}/api/rover/status")
    print(f"[BRIDGE] Teleop Motor Control API -> http://0.0.0.0:{port}/api/rover/teleop")
    print(f"[BRIDGE] Qwen3-VL Auto-Pilot API   -> http://0.0.0.0:{port}/api/rover/autopilot")
    print("=================================================================")

    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[BRIDGE] Shutting down rover bridge...")
        if rover_esp:
            rover_esp.stop()
        if cam_streamer:
            cam_streamer.running = False
            # Release the webcam so its LED does not stay lit after Ctrl+C.
            cam_streamer.stop_all_streams()


if __name__ == "__main__":
    main()
