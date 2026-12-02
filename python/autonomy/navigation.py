"""
navigation.py — GPS waypoint missions + local obstacle-aware steering on the rings.

Two layers, matching the 3-ring split:

  Global (beyond Ring 2): a mission is a list of GPS waypoints the user drops on
      the website map. Distance/bearing to the active waypoint come from the
      GPS fix (great-circle math). GPS is coarse (2-5 m), so it only says
      "which way and how far", never "where exactly the kerb is".

  Local (Rings 0-1): a Vector Field Histogram over the ring map picks the
      free heading closest to the goal bearing. Obstacles in Ring 0 weigh more
      than Ring 1 (closer = more urgent). Whatever this outputs still goes
      through RingGuardian, so the planner can never override AEB.

Position sources, best first: serial GPS (NMEA), a phone's GPS pushed from the
website (Geolocation API), then wheel/command odometry only.
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, field
from typing import List, Optional, Tuple

import numpy as np

from .rings import EgoRingMap

EARTH_R = 6371008.8


# ── geodesy ───────────────────────────────────────────────────────────────
def haversine_m(lat1, lon1, lat2, lon2) -> float:
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dp, dl = p2 - p1, math.radians(lon2 - lon1)
    a = math.sin(dp / 2) ** 2 + math.cos(p1) * math.cos(p2) * math.sin(dl / 2) ** 2
    return 2 * EARTH_R * math.asin(math.sqrt(min(1.0, a)))


def bearing_deg(lat1, lon1, lat2, lon2) -> float:
    """Initial bearing, degrees clockwise from true north."""
    p1, p2 = math.radians(lat1), math.radians(lat2)
    dl = math.radians(lon2 - lon1)
    y = math.sin(dl) * math.cos(p2)
    x = math.cos(p1) * math.sin(p2) - math.sin(p1) * math.cos(p2) * math.cos(dl)
    return (math.degrees(math.atan2(y, x)) + 360.0) % 360.0


def wrap_pi(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


# ── NMEA ──────────────────────────────────────────────────────────────────
def nmea_checksum_ok(sentence: str) -> bool:
    if "*" not in sentence:
        return False
    body, chk = sentence.strip().lstrip("$").split("*", 1)
    calc = 0
    for ch in body:
        calc ^= ord(ch)
    try:
        return calc == int(chk[:2], 16)
    except ValueError:
        return False


def _nmea_coord(value: str, hemi: str) -> Optional[float]:
    if not value:
        return None
    dot = value.index(".") if "." in value else len(value)
    deg = float(value[:dot - 2])
    minutes = float(value[dot - 2:])
    out = deg + minutes / 60.0
    return -out if hemi in ("S", "W") else out


@dataclass
class GpsFix:
    lat: Optional[float] = None
    lon: Optional[float] = None
    alt: Optional[float] = None
    fix_quality: int = 0
    sats: int = 0
    hdop: Optional[float] = None
    speed_mps: Optional[float] = None
    course_deg: Optional[float] = None
    accuracy_m: Optional[float] = None
    source: str = "none"
    t: float = 0.0

    @property
    def valid(self) -> bool:
        return self.lat is not None and self.lon is not None and (time.time() - self.t) < 3.0

    def as_dict(self) -> dict:
        d = dict(self.__dict__)
        d["valid"] = self.valid
        d["age_s"] = round(time.time() - self.t, 2) if self.t else None
        return d


def parse_nmea(sentence: str, fix: GpsFix) -> bool:
    """Update fix from one GGA/RMC sentence. Returns True if position changed."""
    s = sentence.strip()
    if not s.startswith("$") or not nmea_checksum_ok(s):
        return False
    parts = s.split("*")[0].split(",")
    kind = parts[0][3:]
    try:
        if kind == "GGA" and len(parts) >= 10:
            q = int(parts[6] or 0)
            fix.fix_quality = q
            fix.sats = int(parts[7] or 0)
            fix.hdop = float(parts[8]) if parts[8] else None
            if q > 0:
                fix.lat = _nmea_coord(parts[2], parts[3])
                fix.lon = _nmea_coord(parts[4], parts[5])
                fix.alt = float(parts[9]) if parts[9] else None
                fix.accuracy_m = (fix.hdop or 1.0) * 2.5
                fix.source, fix.t = "nmea", time.time()
                return True
        elif kind == "RMC" and len(parts) >= 9:
            if parts[2] == "A":
                fix.lat = _nmea_coord(parts[3], parts[4])
                fix.lon = _nmea_coord(parts[5], parts[6])
                fix.speed_mps = float(parts[7]) * 0.514444 if parts[7] else None
                fix.course_deg = float(parts[8]) if parts[8] else None
                fix.source, fix.t = "nmea", time.time()
                return True
    except (ValueError, IndexError):
        return False
    return False


class GpsReader:
    """Reads NMEA from a serial GPS (u-blox NEO-6M/M8N, BN-220, ...)."""

    def __init__(self, port: str, baud: int = 9600):
        self.port, self.baud = port, baud
        self.fix = GpsFix()
        self.error: Optional[str] = None
        self.running = False

    def start(self) -> "GpsReader":
        self.running = True
        threading.Thread(target=self._run, daemon=True, name="gps").start()
        return self

    def _run(self) -> None:
        try:
            import serial
            ser = serial.Serial(self.port, self.baud, timeout=1.0)
        except Exception as exc:
            self.error = f"cannot open GPS {self.port}: {exc}"
            self.running = False
            return
        while self.running:
            try:
                line = ser.readline().decode("ascii", errors="ignore")
                if line:
                    parse_nmea(line, self.fix)
            except Exception as exc:
                self.error = str(exc)
                time.sleep(0.5)


# ── odometry + heading ────────────────────────────────────────────────────
class Odometry:
    """Dead reckoning from executed wheel commands (no encoders) or encoder ticks.

    Integrated over real elapsed time. Heading can be corrected by an IMU yaw
    or by GPS course-over-ground while moving (complementary filter).
    """

    def __init__(self, max_speed_mps: float = 0.5, track_m: float = 0.175):
        self.max_speed = max_speed_mps
        self.track = track_m
        self.x = self.y = self.yaw = 0.0
        self.v = self.w = 0.0
        self._cmd = (0.0, 0.0)
        self._t = time.time()
        self.lock = threading.Lock()

    def set_command(self, left: float, right: float) -> None:
        with self.lock:
            self._cmd = (left, right)

    def apply_encoders(self, left_ticks: int, right_ticks: int, ticks_per_rev: float,
                       wheel_diameter_m: float, now: Optional[float] = None) -> None:
        """Wheel-encoder odometry. While encoder data keeps arriving it replaces the
        command-based estimate (which drifts whenever wheels slip or stall)."""
        now = now or time.time()
        with self.lock:
            prev = getattr(self, "_enc_prev", None)
            self._enc_prev = (int(left_ticks), int(right_ticks), now)
            if prev is None or ticks_per_rev <= 0:
                return
            m_per_tick = math.pi * wheel_diameter_m / ticks_per_rev
            dl = (int(left_ticks) - prev[0]) * m_per_tick
            dr = (int(right_ticks) - prev[1]) * m_per_tick
            if abs(dl) > 2.0 or abs(dr) > 2.0:  # counter reset / reboot
                return
            dt = max(1e-3, now - prev[2])
            dc, dth = (dl + dr) / 2.0, (dr - dl) / self.track
            self.yaw = wrap_pi(self.yaw + dth)
            self.x += dc * math.cos(self.yaw)
            self.y += dc * math.sin(self.yaw)
            self.v, self.w = dc / dt, dth / dt
            self._enc_at = now

    @property
    def source(self) -> str:
        return "encoders" if time.time() - getattr(self, "_enc_at", 0.0) < 0.6 else "commands"

    def step(self, now: Optional[float] = None) -> Tuple[float, float, float]:
        now = now or time.time()
        with self.lock:
            dt = min(0.5, max(0.0, now - self._t))
            self._t = now
            if now - getattr(self, "_enc_at", 0.0) < 0.6:
                return self.x, self.y, self.yaw  # encoders are integrating
            l, r = self._cmd
            self.v = (l + r) / 2.0 * self.max_speed
            self.w = (r - l) * self.max_speed / self.track
            self.yaw = wrap_pi(self.yaw + self.w * dt)
            self.x += self.v * math.cos(self.yaw) * dt
            self.y += self.v * math.sin(self.yaw) * dt
            return self.x, self.y, self.yaw

    def correct_heading(self, yaw_meas: float, gain: float = 0.15) -> None:
        with self.lock:
            self.yaw = wrap_pi(self.yaw + gain * wrap_pi(yaw_meas - self.yaw))


class HeadingFusion:
    """Absolute (ENU) heading = odometry yaw + learned offset.

    The offset is learned from any absolute heading source: GPS course over
    ground (only trusted while actually driving straight-ish), a phone compass
    pushed from the website, or an IMU magnetometer.
    """

    def __init__(self):
        self.offset = 0.0
        self.known = False
        self.source = "none"
        self.updated_at = 0.0

    def observe(self, yaw_enu: float, odom_yaw: float, gain: float, source: str) -> None:
        target = wrap_pi(yaw_enu - odom_yaw)
        if not self.known:
            self.offset, self.known = target, True
        else:
            self.offset = wrap_pi(self.offset + gain * wrap_pi(target - self.offset))
        self.source, self.updated_at = source, time.time()

    def observe_gps_course(self, fix: "GpsFix", odom_yaw: float, odom_w: float) -> None:
        if fix.valid and fix.course_deg is not None and (fix.speed_mps or 0) > 0.3 and abs(odom_w) < 0.3:
            self.observe(enu_heading_from_compass(fix.course_deg), odom_yaw, 0.2, "gps-course")

    def observe_gps_track(self, fix: "GpsFix", odom_yaw: float, min_dist_m: float = 3.0) -> None:
        """Heading from GPS displacement while driving straight (works at rover speeds,
        where course-over-ground is too noisy)."""
        if not fix.valid:
            self._anchor = None
            return
        a = getattr(self, "_anchor", None)
        if a is None or abs(wrap_pi(odom_yaw - a[2])) > math.radians(10):
            self._anchor = (fix.lat, fix.lon, odom_yaw)
            return
        need = min(8.0, max(min_dist_m, 2 * (fix.accuracy_m or 0)))
        if haversine_m(a[0], a[1], fix.lat, fix.lon) >= need:
            brg = bearing_deg(a[0], a[1], fix.lat, fix.lon)
            mid_yaw = wrap_pi(a[2] + wrap_pi(odom_yaw - a[2]) / 2)
            self.observe(enu_heading_from_compass(brg), mid_yaw, 0.5, "gps-track")
            self._anchor = (fix.lat, fix.lon, odom_yaw)

    def yaw_enu(self, odom_yaw: float) -> float:
        return wrap_pi(odom_yaw + self.offset)

    def as_dict(self) -> dict:
        return {"known": self.known, "source": self.source, "offset_deg": round(math.degrees(self.offset), 1)}


# ── mission ───────────────────────────────────────────────────────────────
@dataclass
class Waypoint:
    lat: float
    lon: float
    label: str = ""


@dataclass
class Mission:
    waypoints: List[Waypoint] = field(default_factory=list)
    index: int = 0
    state: str = "IDLE"  # IDLE | ACTIVE | PAUSED | ARRIVED | BLOCKED | NO_FIX
    arrival_radius_m: float = 2.5
    started_at: float = 0.0

    @property
    def active_wp(self) -> Optional[Waypoint]:
        if 0 <= self.index < len(self.waypoints):
            return self.waypoints[self.index]
        return None


def enu_heading_from_compass(compass_deg: float) -> float:
    """Compass (clockwise from north) -> ENU yaw (counter-clockwise from east), radians."""
    return wrap_pi(math.radians(90.0 - compass_deg))


class VfhPlanner:
    """Vector Field Histogram over Rings 0-1 of the ego map."""

    def __init__(self, sector_deg: float = 5.0, fov_deg: float = 180.0,
                 lookahead_m: float = 2.5, clear_m: float = 0.28):
        self.sector = math.radians(sector_deg)
        self.half_fov = math.radians(fov_deg) / 2.0
        self.lookahead = lookahead_m
        self.clear = clear_m  # robot half width + margin, for sector widening
        self.last = {}

    def choose(self, ring_map: EgoRingMap, goal_bearing: float) -> Tuple[Optional[float], float, dict]:
        """goal_bearing in body frame (rad, + left). Returns (heading, clearance_m, debug)."""
        n = int(round(2 * self.half_fov / self.sector))
        centers = -self.half_fov + (np.arange(n) + 0.5) * self.sector
        obs = ring_map.obstacles_body(min_score=0.3, max_range=self.lookahead)
        hist = np.zeros(n)
        nearest = np.full(n, self.lookahead)
        if obs["x"].size:
            d = np.hypot(obs["x"], obs["y"])
            ang = np.arctan2(obs["y"], obs["x"])
            ring_w = np.where(obs["ring"] == 0, 2.0, 1.0)
            mag = obs["score"] * ring_w * (self.lookahead - np.minimum(d, self.lookahead)) / self.lookahead
            # Widen each obstacle by the robot's half-width at its distance.
            spread = np.arcsin(np.clip(self.clear / np.maximum(d, self.clear), 0, 1))
            for k in range(n):
                hitk = np.abs(wrap_vec(ang - centers[k])) <= spread + self.sector / 2
                if np.any(hitk):
                    hist[k] = mag[hitk].sum()
                    nearest[k] = d[hitk].min()
        threshold = 0.6
        free = hist < threshold
        if not np.any(free):
            self.last = {"blocked": True}
            return None, 0.0, {"blocked": True}
        cost = np.abs(wrap_vec(centers - goal_bearing)) + 0.15 * hist
        cost[~free] = np.inf
        k = int(np.argmin(cost))
        self.last = {"blocked": False, "sector_deg": round(math.degrees(centers[k]), 1),
                     "clearance_m": round(float(nearest[k]), 2),
                     "free_sectors": int(free.sum()), "sectors": n}
        return float(centers[k]), float(nearest[k]), self.last


def wrap_vec(a: np.ndarray) -> np.ndarray:
    return (a + np.pi) % (2 * np.pi) - np.pi


class Navigator:
    """Turns (pose, GPS, ring map, mission) into wheel commands."""

    def __init__(self, ring_map: EgoRingMap, max_speed_mps: float = 0.5, track_m: float = 0.175):
        self.map = ring_map
        self.mission = Mission()
        self.planner = VfhPlanner()
        self.max_speed = max_speed_mps
        self.track = track_m
        self.cruise = 0.55          # normalized cruise command
        self.status = {}
        self.lock = threading.Lock()

    def set_mission(self, waypoints: List[dict], arrival_radius_m: float = 2.5) -> dict:
        with self.lock:
            wps = [Waypoint(float(w["lat"]), float(w["lon"]), str(w.get("label", ""))) for w in waypoints]
            self.mission = Mission(waypoints=wps, arrival_radius_m=float(arrival_radius_m))
            return self.describe()

    def start(self) -> dict:
        with self.lock:
            if self.mission.waypoints:
                self.mission.state = "ACTIVE"
                self.mission.started_at = time.time()
            return self.describe()

    def stop(self, state: str = "PAUSED") -> dict:
        with self.lock:
            if self.mission.state in ("ACTIVE", "BLOCKED", "NO_FIX"):
                self.mission.state = state
            return self.describe()

    def describe(self) -> dict:
        m = self.mission
        return {"state": m.state, "index": m.index, "count": len(m.waypoints),
                "arrival_radius_m": m.arrival_radius_m,
                "waypoints": [w.__dict__ for w in m.waypoints], **self.status}

    def step(self, fix: GpsFix, yaw_enu: float, heading_known: bool = True) -> Tuple[float, float]:
        """One control tick. Returns normalized (left, right). Caller applies the guardian."""
        with self.lock:
            if self.mission.state in ("ACTIVE", "BLOCKED", "NO_FIX") and fix.valid and not heading_known:
                # No compass yet: creep straight so GPS course-over-ground reveals the heading.
                self.status = {"note": "calibrating heading — driving straight briefly"}
                return 0.35, 0.35
            m = self.mission
            if m.state not in ("ACTIVE", "BLOCKED", "NO_FIX"):
                return 0.0, 0.0
            wp = m.active_wp
            if wp is None:
                m.state = "ARRIVED"
                return 0.0, 0.0
            if not fix.valid:
                m.state = "NO_FIX"
                self.status = {"note": "waiting for GPS fix"}
                return 0.0, 0.0
            dist = haversine_m(fix.lat, fix.lon, wp.lat, wp.lon)
            brg = bearing_deg(fix.lat, fix.lon, wp.lat, wp.lon)
            if dist <= m.arrival_radius_m:
                m.index += 1
                if m.index >= len(m.waypoints):
                    m.state = "ARRIVED"
                    self.status = {"distance_m": round(dist, 1), "note": "destination reached"}
                    return 0.0, 0.0
                wp = m.active_wp
                dist = haversine_m(fix.lat, fix.lon, wp.lat, wp.lon)
                brg = bearing_deg(fix.lat, fix.lon, wp.lat, wp.lon)
            goal_body = wrap_pi(enu_heading_from_compass(brg) - yaw_enu)
            heading, clearance, dbg = self.planner.choose(self.map, goal_body)
            if heading is None:
                m.state = "BLOCKED"
                self.status = {"distance_m": round(dist, 1), "bearing_deg": round(brg, 1),
                               "note": "all directions blocked — holding", **dbg}
                return 0.0, 0.0
            m.state = "ACTIVE"
            # Turn in place when the chosen heading is far off; otherwise arc.
            if abs(heading) > math.radians(55):
                turn = 0.45 if heading > 0 else -0.45
                left, right = -turn, turn
            else:
                speed = self.cruise * min(1.0, clearance / 1.2) * (1.0 - min(0.7, abs(heading) / math.pi))
                speed = max(0.18, speed)
                k = 1.6 * heading  # proportional heading control
                left, right = speed - k * 0.25, speed + k * 0.25
            self.status = {"distance_m": round(dist, 1), "bearing_deg": round(brg, 1),
                           "goal_body_deg": round(math.degrees(goal_body), 1),
                           "heading_cmd_deg": round(math.degrees(heading), 1), **dbg}
            return max(-1, min(1, left)), max(-1, min(1, right))
