"""
autonomy — ring-based perception, ADAS, GPS navigation and place memory.

AutonomyHost wires everything into one 10 Hz loop that the hardware bridge
(python/waverover_bridge.py) calls into:

    sensors ─► perception (CameraRanger, LidarReader, SensorGate)
            ─► EgoRingMap (3 rings, confidence decay)        ◄─► PlaceMemory
            ─► RingGuardian (AEB / ACC / FCW, deadman)       ◄── every drive command
            ─► Navigator (GPS mission + VFH on the rings)    ──► drive(source="auto")
"""

from __future__ import annotations

import math
import os
import threading
import time
from typing import Callable, List, Optional

import numpy as np

from .rings import EgoRingMap, RING_PROFILES, RingSpec
from .perception import CameraRanger, SensorGate, LidarReader, parse_ld19_packets, ld_crc8
from .guardian import RingGuardian, GuardianConfig
from .navigation import (GpsFix, GpsReader, Odometry, HeadingFusion, Navigator, parse_nmea,
                         haversine_m, bearing_deg, enu_heading_from_compass)
from .memory import PlaceMemory, geohash_encode, geohash_center

__all__ = ["AutonomyHost", "EgoRingMap", "RING_PROFILES", "RingSpec", "CameraRanger", "SensorGate",
           "LidarReader", "RingGuardian", "GuardianConfig", "GpsFix", "GpsReader", "Odometry",
           "HeadingFusion", "Navigator", "PlaceMemory", "parse_nmea", "parse_ld19_packets", "ld_crc8",
           "haversine_m", "bearing_deg", "geohash_encode", "geohash_center", "enu_heading_from_compass"]


class AutonomyHost:
    def __init__(self, drive_fn: Callable[[float, float, str], None], stop_fn: Callable[[], None],
                 profile: str = "rover", memory_dir: Optional[str] = None,
                 max_speed_mps: float = 0.5, track_m: float = 0.175,
                 camera: Optional[CameraRanger] = None):
        self.map = EgoRingMap(profile)
        self.guardian = RingGuardian(self.map, GuardianConfig(max_speed_mps=max_speed_mps, track_m=track_m))
        self.odom = Odometry(max_speed_mps, track_m)
        self.heading = HeadingFusion()
        self.nav = Navigator(self.map, max_speed_mps, track_m)
        self.camera = camera or CameraRanger()
        self.gates = {"camera": SensorGate("camera", 0.8), "lidar": SensorGate("lidar", 0.5),
                      "range": SensorGate("range", 0.5)}
        self.fix = GpsFix()
        self.gps_reader: Optional[GpsReader] = None
        self.lidar: Optional[LidarReader] = None
        self.memory = PlaceMemory(self.map, memory_dir or os.path.join(os.getcwd(), "results", "place_memory"))
        self._drive, self._stop = drive_fn, stop_fn
        self.objects: List[dict] = []      # last ranged camera objects (HUD)
        self.objects_at = 0.0
        self._lidar_ts = 0.0
        self.running = False
        self.guardian.sensor_fresh = self.perception_fresh

    # ── sensors in ────────────────────────────────────────────────────────
    def attach_gps(self, port: str, baud: int = 9600) -> None:
        self.gps_reader = GpsReader(port, baud).start()
        self.fix = self.gps_reader.fix

    def attach_lidar(self, port: str, kind: str = "ld19", baud: Optional[int] = None,
                     mount_yaw_deg: float = 0.0) -> None:
        self.lidar = LidarReader(port, kind, baud, mount_yaw_deg=mount_yaw_deg).start()

    def push_gps(self, lat: float, lon: float, accuracy_m: Optional[float] = None,
                 heading_deg: Optional[float] = None, speed_mps: Optional[float] = None,
                 source: str = "browser") -> dict:
        """A fix from the website (phone Geolocation API) when no serial GPS is fitted."""
        if self.gps_reader is not None and self.gps_reader.fix.valid:
            return {"accepted": False, "reason": "serial GPS active"}
        f = self.fix
        f.lat, f.lon, f.accuracy_m = float(lat), float(lon), accuracy_m
        f.speed_mps, f.course_deg = speed_mps, heading_deg
        f.fix_quality, f.source, f.t = 1, source, time.time()
        return {"accepted": True}

    def push_compass(self, compass_deg: float, source: str = "browser-compass") -> None:
        """Absolute heading from a phone magnetometer / IMU (degrees clockwise from north)."""
        self.heading.observe(enu_heading_from_compass(float(compass_deg)), self.odom.yaw, 0.3, source)

    def on_camera(self, frame_bgr, detections: List[dict]) -> None:
        if frame_bgr is None:
            return
        h, w = frame_bgr.shape[:2]
        gate = self.gates["camera"].update_camera(frame_bgr)
        pts, conf, cls, info = self.camera.detections_to_points(detections, w, h, gate)
        if len(pts):
            self.map.insert_hits(pts, conf, cls)
        self.objects = info
        self.objects_at = time.time()

    def on_range(self, forward_m: Optional[float]) -> None:
        """Single forward range sensor (ultrasonic / ToF) reported by the firmware."""
        valid = forward_m is not None and 0.02 < forward_m < 4.0
        g = self.gates["range"].update_range(valid)
        if valid:
            self.map.insert_hits(np.array([[forward_m + self.guardian.cfg.front_m, 0.0]]),
                                 np.array([0.9 * g], np.float32))

    def perception_fresh(self) -> bool:
        now = time.time()
        return any(g.freshness(now) > 0.99 and g.value > 0.2 for g in self.gates.values())

    # ── commands out ──────────────────────────────────────────────────────
    def filter_command(self, left: float, right: float, source: str) -> tuple:
        out = self.guardian.filter(left, right, source)
        self.odom.set_command(*out)
        return out

    # ── loop ──────────────────────────────────────────────────────────────
    def start(self) -> "AutonomyHost":
        self.running = True
        threading.Thread(target=self._loop, daemon=True, name="autonomy").start()
        return self

    def _loop(self) -> None:
        last, last_mem = time.time(), 0.0
        while self.running:
            now = time.time()
            dt, last = now - last, now
            try:
                x, y, yaw = self.odom.step(now)
                self.map.set_pose(x, y, yaw)
                self.map.decay(dt, self.odom.v)
                if self.lidar is not None:
                    pts, ts = self.lidar.latest()
                    if ts > self._lidar_ts:
                        self._lidar_ts = ts
                        g = self.gates["lidar"].update_lidar(len(pts))
                        if len(pts):
                            self.map.insert_free_rays(pts)
                            self.map.insert_hits(pts, np.full(len(pts), 0.9 * g, np.float32))
                self.heading.observe_gps_course(self.fix, self.odom.yaw, self.odom.w)
                self.heading.observe_gps_track(self.fix, self.odom.yaw)
                if now - last_mem > 1.0:
                    last_mem = now
                    self.memory.update(self.fix)
                if self.guardian.deadman_expired(now):
                    self._stop()
                    self.odom.set_command(0.0, 0.0)
                if self.nav.mission.state in ("ACTIVE", "BLOCKED", "NO_FIX"):
                    l, r = self.nav.step(self.fix, self.heading.yaw_enu(self.odom.yaw), self.heading.known)
                    self._drive(l, r, "auto")
            except Exception as exc:  # never let the safety loop die
                print(f"[AUTONOMY] loop error: {exc}")
            time.sleep(max(0.0, 0.1 - (time.time() - now)))

    # ── views for the API ─────────────────────────────────────────────────
    def map_view(self, max_cells: int = 1500) -> dict:
        obs = self.map.obstacles_body(min_score=0.25)
        n = obs["x"].size
        if n > max_cells:
            keep = np.argsort(-obs["score"])[:max_cells]
            obs = {k: v[keep] for k, v in obs.items()}
        return {"profile": self.map.profile,
                "rings": [{"level": s.level, "min_m": s.min_range, "max_m": s.max_range, "cell_m": s.cell}
                          for s in self.map.specs],
                "cells": [[round(float(a), 3), round(float(b), 3), round(float(c), 2), int(d), int(e), bool(f)]
                          for a, b, c, d, e, f in zip(obs["x"], obs["y"], obs["score"], obs["ring"],
                                                       obs["cls"], obs["mem"])],
                "cell_fields": ["x", "y", "score", "ring", "cls", "mem"],
                "objects": self.objects if time.time() - self.objects_at < 1.5 else [],
                "pose": {"x": round(self.odom.x, 3), "y": round(self.odom.y, 3),
                         "yaw_deg": round(math.degrees(self.odom.yaw), 1)},
                "total_cells": int(n)}

    def state(self) -> dict:
        now = time.time()
        yaw_enu = self.heading.yaw_enu(self.odom.yaw)
        return {"adas": self.guardian.snapshot(),
                "sensors": {k: g.state(now) for k, g in self.gates.items()},
                "perception_fresh": self.perception_fresh(),
                "gps": self.fix.as_dict(),
                "gps_error": self.gps_reader.error if self.gps_reader else None,
                "lidar_error": self.lidar.error if self.lidar else None,
                "heading": {**self.heading.as_dict(),
                            "compass_deg": round((90.0 - math.degrees(yaw_enu)) % 360.0, 1)},
                "nav": self.nav.describe(),
                "memory": self.memory.state(),
                "odometry": {"source": self.odom.source, "x": round(self.odom.x, 3), "y": round(self.odom.y, 3),
                             "yaw_deg": round(math.degrees(self.odom.yaw), 1), "v": round(self.odom.v, 3)}}
