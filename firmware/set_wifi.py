#!/usr/bin/env python3
"""
set_wifi.py — Put the ESP32-CAM (or the ESP32 rover) on your Wi-Fi over USB.

The password is typed by you (hidden), sent once over the USB cable and stored
in the board's own flash (NVS). It is not printed, logged or written to any file.

Usage:
    python firmware/set_wifi.py            # asks for the port, network and password
    python firmware/set_wifi.py COM8       # Windows
    python firmware/set_wifi.py /dev/ttyUSB0
    python firmware/set_wifi.py COM8 --clear   # forget Wi-Fi -> board starts its own hotspot

Notes:
  * The ESP32 only supports 2.4 GHz networks. A phone hotspot works well: set it
    to 2.4 GHz (and WPA2 if it offers the choice).
  * Close the Arduino Serial Monitor and stop waverover_bridge.py first — only one
    program can use the USB port at a time.
"""
import getpass
import json
import re
import subprocess
import sys
import time

try:
    import serial
    import serial.tools.list_ports
except ImportError:
    sys.exit("pyserial is missing: pip install pyserial")


def current_ssid():
    """Name of the Wi-Fi this computer is on (Windows), used as the suggested default."""
    try:
        out = subprocess.run(["netsh", "wlan", "show", "interfaces"], capture_output=True,
                             text=True, errors="ignore", timeout=5).stdout
        m = re.search(r"^\s*SSID\s*:\s*(.+)$", out, re.M)
        return m.group(1).strip() if m else ""
    except Exception:
        return ""


def pick_port():
    ports = [p for p in serial.tools.list_ports.comports() if "Bluetooth" not in (p.description or "")]
    if not ports:
        sys.exit("No USB serial port found. Plug the board in (data cable) and try again.")
    if len(ports) == 1:
        print(f"Using {ports[0].device} ({ports[0].description})")
        return ports[0].device
    for i, p in enumerate(ports):
        print(f"  [{i}] {p.device}  {p.description}")
    return ports[int(input("Port number: ").strip() or 0)].device


def open_port(port):
    s = serial.Serial()
    s.port, s.baudrate, s.timeout = port, 115200, 0.1
    s.dtr = False  # do not reset the board / hold it in the bootloader
    s.rts = False
    s.open()
    return s


def read_for(s, seconds):
    end, buf = time.time() + seconds, b""
    while time.time() < end:
        buf += s.read(4096)
    return buf.decode("utf-8", "replace").replace("\r", "")


def main():
    args = [a for a in sys.argv[1:] if not a.startswith("--")]
    port = args[0] if args else pick_port()
    s = open_port(port)
    time.sleep(0.3)
    s.reset_input_buffer()

    if "--clear" in sys.argv:
        s.write(b'{"cmd":"wifi_clear"}\n')
        print(read_for(s, 15))
        return

    default = current_ssid()
    ssid = input(f"Wi-Fi name (2.4 GHz){f' [{default}]' if default else ''}: ").strip() or default
    if not ssid:
        sys.exit("No network name given.")
    password = getpass.getpass(f"Password for '{ssid}' (hidden): ")
    s.write((json.dumps({"cmd": "wifi", "ssid": ssid, "pass": password}) + "\n").encode())
    password = None
    print("Sent. The board saves it and reboots; waiting for it to join the network...")
    log = read_for(s, 25)
    s.close()

    ip = None
    for line in log.split("\n"):
        line = line.strip()
        if not line:
            continue
        if line.startswith("[") or line.startswith("{"):
            print("  " + line[:160])
        m = re.search(r"(?:IP|STA connected, IP)\s+(\d+\.\d+\.\d+\.\d+)", line)
        if m and not m.group(1).startswith("192.168.4."):
            ip = m.group(1)
    if ip:
        cam = "foveated-esp32-cam" in log
        print(f"\nConnected. Board IP: {ip}")
        if cam:
            print(f"Camera stream: http://{ip}:81/stream")
            print("Start the bridge with:")
            print(f"  python python/waverover_bridge.py --board esp32-cam --camera-url http://{ip}:81/stream")
        else:
            print(f"Rover page: http://{ip}/   Bridge: --board esp32 --rover-ip {ip}")
    else:
        print("\nThe board did not report a network IP. Check the name/password, that the network is "
              "2.4 GHz, and that WPA3-only is off (use WPA2 or WPA2/WPA3). It falls back to its own hotspot.")


if __name__ == "__main__":
    main()
