"""
perception.py — Turn raw sensor output into obstacles the 3-ring map can use.

1. CameraRanger: metric range + bearing for a 2D detection box using camera
   geometry (pinhole + flat ground), with a known-object-height fallback.
   Replaces the old "edge density -> pseudo-depth" heuristic.
2. SensorGate: per-sensor reliability in 0..1, computed independently for
   each sensor (sigmoid, NOT softmax). Idea taken from DRUM (Kim et al.,
   "Dense Reliability Utilization Module"): sensors degrade locally and
   independently, so one sensor's trust must not be "paid for" by another.
   Here the gate is a fixed function of measurable signal quality instead of a
   learned network, so it runs on a Raspberry Pi with no training data.
3. LD19/LD06 LiDAR packet parser + background readers (LD19 built in,
   RPLIDAR via the optional `rplidar` package).
"""

from __future__ import annotations

import math
import struct
import threading
import time
from dataclasses import dataclass, field
from typing import Dict, List, Optional, Tuple

import numpy as np

try:
    import cv2
except ImportError:  # pragma: no cover
    cv2 = None


# ─────────────────────────────────────────────────────────────────────────────
# 1. Camera geometry
# ─────────────────────────────────────────────────────────────────────────────
# Typical real-world heights (m) for the size-based range fallback (COCO labels).
KNOWN_HEIGHT_M: Dict[str, float] = {
    "person": 1.70, "car": 1.50, "truck": 3.0, "bus": 3.2, "motorcycle": 1.2,
    "bicycle": 1.1, "vehicle": 1.5, "dog": 0.55, "cat": 0.3, "chair": 0.9,
    "bench": 0.85, "potted plant": 0.6, "fire hydrant": 0.75, "stop sign": 2.1,
    "suitcase": 0.65, "backpack": 0.5, "couch": 0.85, "dining table": 0.75,
    "bed": 0.6, "tv": 0.6, "traffic light": 3.0, "parking meter": 1.3,
}
DYNAMIC_LABELS = {"person", "car", "truck", "bus", "motorcycle", "bicycle", "vehicle", "dog", "cat", "horse", "cow"}


@dataclass
class CameraRanger:
    hfov_deg: float = 62.0      # horizontal field of view
    height_m: float = 0.12      # lens height above ground
    pitch_deg: float = 0.0      # +down
    mount_x_m: float = 0.10     # camera position ahead of the rover origin

    def intrinsics(self, w: int, h: int) -> Tuple[float, float, float]:
        fx = (w / 2.0) / math.tan(math.radians(self.hfov_deg) / 2.0)
        return fx, w / 2.0, h / 2.0

    def box_range(self, box, label: str, w: int, h: int) -> Optional[dict]:
        """box = [x, y, bw, bh] in pixels. Returns range/bearing/width in metres."""
        x, y, bw, bh = [float(v) for v in box]
        if bw <= 1 or bh <= 1:
            return None
        fx, cx, cy = self.intrinsics(w, h)
        fy = fx
        u_mid = x + bw / 2.0
        bearing = -math.atan2(u_mid - cx, fx)  # + = left (REP-103)
        ranges = []
        method = None
        # Ground-contact method: valid when the box bottom is below the horizon
        # and not cut off by the frame edge.
        v_bottom = y + bh
        below = math.atan2(v_bottom - cy, fy) + math.radians(self.pitch_deg)
        if v_bottom < h - 2 and below > math.radians(0.8):
            ranges.append(self.height_m / math.tan(below))
            method = "ground"
        # Size method: needs a known class height.
        H = KNOWN_HEIGHT_M.get(label)
        if H:
            ranges.append(H * fy / bh)
            method = "size" if method is None else "ground+size"
        if not ranges:
            # Unknown class touching the bottom edge: assume it is close.
            ranges.append(max(0.25, self.height_m / math.tan(math.radians(25))))
            method = "edge"
        rng = min(ranges)  # conservative for safety
        rng = max(0.15, min(rng, 60.0))
        forward = rng * math.cos(bearing) + self.mount_x_m
        lateral = rng * math.sin(bearing)
        width_m = max(0.15, bw * rng / fx)
        return {"range_m": rng, "bearing_rad": bearing, "x": forward, "y": lateral,
                "width_m": width_m, "method": method}

    def detections_to_points(self, dets: List[dict], w: int, h: int, gate: float = 1.0):
        """Body-frame obstacle points spanning each box's width, plus per-point trust."""
        pts, conf, cls, info = [], [], [], []
        for d in dets:
            label = str(d.get("label", "")).lower()
            r = self.box_range(d.get("box", [0, 0, 0, 0]), label, w, h)
            if r is None:
                continue
            n = max(2, min(9, int(r["width_m"] / 0.08)))
            # Points across the object's near face, perpendicular to the ray.
            off = np.linspace(-r["width_m"] / 2, r["width_m"] / 2, n)
            b = r["bearing_rad"]
            px = r["x"] - off * math.sin(b)
            py = r["y"] + off * math.cos(b)
            c = float(d.get("conf", 0.5)) * gate
            pts.append(np.stack([px, py], axis=1))
            conf.append(np.full(n, c, dtype=np.float32))
            cls.append(np.full(n, 1 if label in DYNAMIC_LABELS else 0, dtype=np.int8))
            info.append({**r, "label": label, "conf": round(c, 3), "id": d.get("id"),
                         "box": [round(float(v), 1) for v in d.get("box", [0, 0, 0, 0])]})
        if not pts:
            return np.zeros((0, 2)), np.zeros(0, np.float32), np.zeros(0, np.int8), []
        return np.concatenate(pts), np.concatenate(conf), np.concatenate(cls), info


# ─────────────────────────────────────────────────────────────────────────────
# 2. Independent per-sensor reliability gates
# ─────────────────────────────────────────────────────────────────────────────
def _sigmoid(z: float) -> float:
    return 1.0 / (1.0 + math.exp(-z))


@dataclass
class SensorGate:
    """g = sigmoid(k * (quality - q0)) * freshness. One gate per sensor, no softmax."""
    name: str
    stale_after_s: float = 0.6
    value: float = 0.0
    quality: float = 0.0
    last_update: float = 0.0
    detail: Dict[str, float] = field(default_factory=dict)

    def freshness(self, now: Optional[float] = None) -> float:
        age = (now or time.time()) - self.last_update
        if age <= self.stale_after_s:
            return 1.0
        return max(0.0, 1.0 - (age - self.stale_after_s) / self.stale_after_s)

    def current(self, now: Optional[float] = None) -> float:
        return self.value * self.freshness(now)

    def update_camera(self, frame_bgr) -> float:
        """Quality from exposure (not too dark / not blown out) and sharpness."""
        if cv2 is None or frame_bgr is None:
            return self.value
        small = cv2.resize(frame_bgr, (160, 120))
        gray = cv2.cvtColor(small, cv2.COLOR_BGR2GRAY)
        mean = float(gray.mean()) / 255.0
        clipped = float(np.mean((gray < 8) | (gray > 247)))
        sharp = float(cv2.Laplacian(gray, cv2.CV_32F).var())
        exposure = 1.0 - min(1.0, abs(mean - 0.45) / 0.45) - clipped
        sharpness = min(1.0, sharp / 120.0)
        q = 0.6 * exposure + 0.4 * sharpness
        self.quality = q
        self.value = _sigmoid(8.0 * (q - 0.30))
        self.detail = {"exposure": round(exposure, 3), "sharpness": round(sharpness, 3)}
        self.last_update = time.time()
        return self.value

    def update_lidar(self, n_points: int, expected: int = 360) -> float:
        q = min(1.0, n_points / max(1, expected))
        self.quality = q
        self.value = _sigmoid(10.0 * (q - 0.25))
        self.detail = {"returns": n_points}
        self.last_update = time.time()
        return self.value

    def update_range(self, valid: bool) -> float:
        self.quality = 1.0 if valid else 0.0
        self.value = 0.95 if valid else 0.05
        self.last_update = time.time()
        return self.value

    def state(self, now: Optional[float] = None) -> dict:
        return {"name": self.name, "gate": round(self.current(now), 3), "quality": round(self.quality, 3),
                "fresh": self.freshness(now) > 0.99, **self.detail}


# ─────────────────────────────────────────────────────────────────────────────
# 3. LiDAR drivers
# ─────────────────────────────────────────────────────────────────────────────
def _ld_crc_table() -> List[int]:
    table = []
    for i in range(256):
        crc = i
        for _ in range(8):
            crc = ((crc << 1) ^ 0x4D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
        table.append(crc)
    return table


_LD_CRC = _ld_crc_table()
LD_PACKET_LEN = 47


def ld_crc8(data: bytes) -> int:
    crc = 0
    for b in data:
        crc = _LD_CRC[(crc ^ b) & 0xFF]
    return crc


def parse_ld19_packets(buf: bytearray):
    """Consume complete LD19/LD06 packets from buf. Returns list of (angle_deg, dist_m, intensity)."""
    points = []
    while True:
        start = buf.find(b"\x54\x2c")
        if start < 0:
            del buf[:max(0, len(buf) - 1)]
            return points
        if start:
            del buf[:start]
        if len(buf) < LD_PACKET_LEN:
            return points
        pkt = bytes(buf[:LD_PACKET_LEN])
        if ld_crc8(pkt[:-1]) != pkt[-1]:
            del buf[:1]  # resync
            continue
        del buf[:LD_PACKET_LEN]
        start_a = struct.unpack_from("<H", pkt, 4)[0] / 100.0
        end_a = struct.unpack_from("<H", pkt, 42)[0] / 100.0
        span = (end_a - start_a) % 360.0
        for i in range(12):
            dist_mm, inten = struct.unpack_from("<HB", pkt, 6 + 3 * i)
            ang = (start_a + span * i / 11.0) % 360.0
            if dist_mm > 0:
                points.append((ang, dist_mm / 1000.0, inten))


class LidarReader:
    """Background 360° scan reader. latest() -> (Nx2 body-frame points, timestamp).

    LD19/LD06 report angles clockwise; we convert to REP-103 (CCW, x forward).
    mount_yaw_deg rotates the scan if the sensor's 0° is not the rover's front.
    """

    def __init__(self, port: str, kind: str = "ld19", baud: Optional[int] = None,
                 mount_yaw_deg: float = 0.0, mount_x_m: float = 0.0,
                 min_range: float = 0.05, max_range: float = 12.0):
        self.port, self.kind = port, kind.lower()
        self.baud = baud or (230400 if self.kind in ("ld19", "ld06") else 115200)
        self.mount_yaw = math.radians(mount_yaw_deg)
        self.mount_x = mount_x_m
        self.min_range, self.max_range = min_range, max_range
        self._lock = threading.Lock()
        self._scan = np.zeros((0, 2))
        self._ts = 0.0
        self.error: Optional[str] = None
        self.running = False

    def start(self) -> "LidarReader":
        self.running = True
        target = self._run_ld if self.kind in ("ld19", "ld06") else self._run_rplidar
        threading.Thread(target=target, daemon=True, name=f"lidar-{self.kind}").start()
        return self

    def latest(self):
        with self._lock:
            return self._scan.copy(), self._ts

    def _publish(self, ang_rad: np.ndarray, dist: np.ndarray) -> None:
        keep = (dist >= self.min_range) & (dist <= self.max_range)
        a, d = ang_rad[keep] + self.mount_yaw, dist[keep]
        pts = np.stack([d * np.cos(a) + self.mount_x, d * np.sin(a)], axis=1)
        with self._lock:
            self._scan, self._ts = pts, time.time()

    def _run_ld(self) -> None:
        try:
            import serial
            ser = serial.Serial(self.port, self.baud, timeout=0.1)
        except Exception as exc:
            self.error = f"cannot open {self.port}: {exc}"
            self.running = False
            return
        buf = bytearray()
        acc_a, acc_d, last_a = [], [], None
        while self.running:
            chunk = ser.read(512)
            if not chunk:
                continue
            buf.extend(chunk)
            for ang, dist, _ in parse_ld19_packets(buf):
                if last_a is not None and ang < last_a - 180:  # wrapped past 360 -> full rotation
                    if acc_a:
                        # LD19 angles are clockwise: negate for counter-clockwise REP-103.
                        self._publish(-np.radians(np.array(acc_a)), np.array(acc_d))
                    acc_a, acc_d = [], []
                acc_a.append(ang); acc_d.append(dist); last_a = ang
        ser.close()

    def _run_rplidar(self) -> None:
        try:
            from rplidar import RPLidar  # pip install rplidar-roboticia
            lidar = RPLidar(self.port, baudrate=self.baud)
        except Exception as exc:
            self.error = f"RPLIDAR unavailable ({exc}); pip install rplidar-roboticia"
            self.running = False
            return
        try:
            for scan in lidar.iter_scans(max_buf_meas=3000):
                if not self.running:
                    break
                if scan:
                    arr = np.array(scan)  # (quality, angle_deg CW, dist_mm)
                    self._publish(-np.radians(arr[:, 1]), arr[:, 2] / 1000.0)
        except Exception as exc:
            self.error = str(exc)
        finally:
            try:
                lidar.stop(); lidar.disconnect()
            except Exception:
                pass
