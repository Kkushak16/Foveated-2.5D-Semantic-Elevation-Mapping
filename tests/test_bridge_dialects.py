"""Board handshake + command encoding in python/waverover_bridge.py (no hardware needed)."""
import json
import os
import sys
import time
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "python"))

import waverover_bridge as wb  # noqa: E402


class FakeSerial:
    def __init__(self, replies):
        self.replies, self.written, self.port = list(replies), [], "COMX"

    def reset_input_buffer(self):
        pass

    def write(self, b):
        self.written.append(b)
        return len(b)

    def flush(self):
        pass

    def readline(self):
        time.sleep(0.005)
        return (self.replies.pop(0) + "\n").encode() if self.replies else b""

    def close(self):
        pass


class DialectTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        wb.WaveRoverESP32._connect = lambda self: None  # never touch real ports
        cls.r = wb.WaveRoverESP32()

    def test_handshake_identifies_boards(self):
        cases = {
            "esp32fw": ['{"fw":"foveated-esp32-rover","ver":"1.0.0","v":7.9,"left":0,"right":0}'],
            "unoq": ['{"status":"ARDUINO_WAVE_ROVER_READY","baud":115200}'],
            "waveshare": ["boot noise", '{"T":1001,"L":0,"R":0,"v":11.9}'],
            "generic": ['{"battery":12.1}'],
            "camera": ['{"fw":"foveated-esp32-cam","ver":"1.0.0","ip":"192.168.4.1"}'],
            None: [],
        }
        for expect, lines in cases.items():
            with self.subTest(expect=expect):
                self.assertEqual(self.r._identify_dialect(FakeSerial(lines), wait_s=0.2), expect)

    def test_drive_encoding_per_dialect(self):
        expected = {
            "unoq": {"T": 1, "L": 255, "R": -128},
            "waveshare": {"T": 1, "L": 0.5, "R": -0.251},
            "generic": {"cmd": "drive", "left": 1.0, "right": -0.502},
            "esp32fw": {"cmd": "drive", "left": 1.0, "right": -0.502},
        }
        for dialect, want in expected.items():
            with self.subTest(dialect=dialect):
                self.r.dialect = dialect
                self.assertEqual(self.r._encode_drive(1.0, -128 / 255), want)
        self.r.dialect = "esp32fw"
        self.assertEqual(self.r._encode_stop(), {"cmd": "stop"})
        self.assertIsNone(self.r._keepalive_cmd())

    def test_wifi_status_classification(self):
        self.r.rover_ip = "192.168.4.1"
        self.r._classify_wifi(json.dumps({"fw": "foveated-esp32-rover", "ver": "1.0.0", "v": 7.6, "rssi": -60}))
        self.assertEqual(self.r.dialect, "esp32fw")
        self.assertEqual(self.r.voltage, 7.6)
        self.r._classify_wifi('{"V": 11.8}')
        self.assertEqual(self.r.dialect, "waveshare")


if __name__ == "__main__":
    unittest.main()
