"""
guardian.py — RingGuardian: car-style ADAS for the rover, built on the 3 rings.

Every motor command (manual teleop OR autopilot) passes through filter().
The guardian predicts where the commanded (v, w) will take the rover, sweeps
the rover's footprint along that arc through the 3-ring map, and finds the
free distance before the first obstacle. From that it computes:

  * stopping distance  d_stop = v * t_react + v^2 / (2 * a_brake)
  * time-to-collision  TTC    = d_free / |v|

and maps the result onto the three rings:

  Ring 0 (near) — AEB / BRAKE  : d_free <= d_stop + margin, or TTC < ttc_brake
                                 -> forward motion toward the obstacle is cut to 0
  Ring 1 (mid)  — CAUTION / ACC: TTC < ttc_caution -> speed capped so that
                                 TTC never drops below ttc_caution
  Ring 2 (far)  — WARN / FCW   : TTC < ttc_warn -> warning only, no intervention

The zone thresholds are in TIME, so they scale with speed: at walking pace the
"brake ring" is a few centimetres, at full speed it grows. The geometric rings
(fine near / coarse far) still decide resolution; time decides the action.

Also handled here:
  * deadman: a manual command that is not refreshed is cancelled
  * stale perception: no fresh sensor -> manual "limp" speed cap, autopilot stop
  * side proximity (blind-spot style) warnings
"""

from __future__ import annotations

import math
import threading
import time
from dataclasses import dataclass, asdict
from typing import Dict, List, Optional, Tuple

import numpy as np

from .rings import EgoRingMap


@dataclass
class GuardianConfig:
    max_speed_mps: float = 0.5        # rover speed at command 1.0 (Wave Rover ~0.5 m/s)
    track_m: float = 0.175            # wheel track
    half_width_m: float = 0.11        # half of the rover body width
    front_m: float = 0.14             # rover origin -> front bumper
    margin_m: float = 0.06            # safety clearance added to the footprint
    a_brake: float = 1.2              # achievable deceleration, m/s^2
    t_react: float = 0.20             # sensing + command latency, s
    ttc_brake: float = 0.9            # s
    ttc_caution: float = 2.0          # s
    ttc_warn: float = 3.5             # s
    min_score: float = 0.30           # map cell score counted as an obstacle
    side_warn_m: float = 0.30         # lateral proximity warning
    limp_scale: float = 0.4           # manual speed cap when perception is stale
    deadman_manual_s: float = 0.6     # manual command lifetime without refresh
    adas_enabled: bool = True         # speed capping + warnings
    aeb_enabled: bool = True          # automatic emergency braking


class RingGuardian:
    def __init__(self, ring_map: EgoRingMap, config: Optional[GuardianConfig] = None):
        self.map = ring_map
        self.cfg = config or GuardianConfig()
        self.lock = threading.Lock()
        self.sensor_fresh = lambda: True     # set by the host: any perception sensor fresh?
        self.extra_obstacles = lambda: None  # optional callable -> (x, y, score) arrays, body frame
        self.last_manual_at = 0.0
        self.last_cmd: Tuple[float, float] = (0.0, 0.0)
        self.counters = {"aeb": 0, "capped": 0, "deadman": 0}
        self._aeb_latched = False
        self.state: Dict = {"zone": "IDLE", "ring": None, "ttc_s": None, "d_free_m": None,
                            "d_stop_m": 0.0, "speed_scale": 1.0, "warnings": [], "source": None}

    # ── public ────────────────────────────────────────────────────────────
    def configure(self, **kw) -> dict:
        with self.lock:
            for k, v in kw.items():
                if hasattr(self.cfg, k):
                    cur = getattr(self.cfg, k)
                    setattr(self.cfg, k, type(cur)(v))
            return asdict(self.cfg)

    def filter(self, left: float, right: float, source: str = "manual") -> Tuple[float, float]:
        """left/right normalized wheel commands in [-1, 1] -> safe commands."""
        left = max(-1.0, min(1.0, float(left)))
        right = max(-1.0, min(1.0, float(right)))
        now = time.time()
        if source == "manual":
            self.last_manual_at = now
        with self.lock:
            cfg = self.cfg
            warnings: List[str] = []
            v = (left + right) / 2.0 * cfg.max_speed_mps
            w = (right - left) * cfg.max_speed_mps / cfg.track_m
            fresh = bool(self.sensor_fresh())
            scale = 1.0
            if not fresh:
                warnings.append("PERCEPTION_STALE")
                if source == "auto":
                    self._set_state("STOP_NO_PERCEPTION", None, None, None, 0.0, 0.0, warnings, source)
                    self.last_cmd = (0.0, 0.0)
                    return 0.0, 0.0
                scale = cfg.limp_scale if cfg.adas_enabled else 1.0

            if abs(v) < 1e-3:
                self._aeb_latched = False
                side = self._side_warnings()
                warnings += side
                self._set_state("SPIN" if abs(w) > 1e-3 else "IDLE", None, None, None, 0.0,
                                scale, warnings, source)
                out = (left * scale, right * scale)
                self.last_cmd = out
                return out

            d_free, crit_ring = self._free_distance(v, w)
            d_stop = abs(v) * cfg.t_react + v * v / (2.0 * cfg.a_brake)
            ttc = d_free / abs(v) if d_free is not None else None
            zone = "CLEAR"
            if d_free is not None:
                if cfg.aeb_enabled and (d_free <= d_stop + cfg.margin_m or ttc < cfg.ttc_brake):
                    zone = "BRAKE"
                    scale = 0.0
                    if not self._aeb_latched:
                        self.counters["aeb"] += 1
                        self._aeb_latched = True
                    warnings.append("AEB")
                elif cfg.adas_enabled and ttc < cfg.ttc_caution:
                    zone = "CAUTION"
                    v_allowed = d_free / cfg.ttc_caution
                    scale = min(scale, max(0.0, v_allowed / abs(v)))
                    self.counters["capped"] += 1
                    warnings.append("SPEED_CAPPED")
                elif ttc < cfg.ttc_warn:
                    zone = "WARN"
                    warnings.append("FCW")
            if zone != "BRAKE":
                self._aeb_latched = False
            warnings += self._side_warnings()
            self._set_state(zone, crit_ring, ttc, d_free, d_stop, scale, warnings, source)
            out = (left * scale, right * scale)
            self.last_cmd = out
            return out

    def deadman_expired(self, now: Optional[float] = None) -> bool:
        """True once a moving manual command was not refreshed in time."""
        now = now or time.time()
        moving = abs(self.last_cmd[0]) > 1e-3 or abs(self.last_cmd[1]) > 1e-3
        if moving and self.state.get("source") == "manual" and \
                now - self.last_manual_at > self.cfg.deadman_manual_s:
            self.counters["deadman"] += 1
            self.last_cmd = (0.0, 0.0)
            return True
        return False

    def snapshot(self) -> dict:
        with self.lock:
            return {**self.state, "counters": dict(self.counters), "config": asdict(self.cfg),
                    "profile": self.map.profile,
                    "rings": [{"level": s.level, "min_m": s.min_range, "max_m": s.max_range,
                               "cell_m": s.cell} for s in self.map.specs]}

    # ── internals ─────────────────────────────────────────────────────────
    def _set_state(self, zone, ring, ttc, d_free, d_stop, scale, warnings, source):
        self.state = {"zone": zone, "ring": ring,
                      "ttc_s": None if ttc is None else round(ttc, 2),
                      "d_free_m": None if d_free is None else round(d_free, 3),
                      "d_stop_m": round(d_stop, 3), "speed_scale": round(scale, 3),
                      "warnings": warnings, "source": source, "t": time.time()}

    def _obstacles(self):
        obs = self.map.obstacles_body(min_score=self.cfg.min_score, max_range=self.map.max_range)
        xs, ys = obs["x"], obs["y"]
        extra = self.extra_obstacles()
        if extra is not None and len(extra[0]):
            xs = np.concatenate([xs, extra[0]]); ys = np.concatenate([ys, extra[1]])
        return xs, ys

    def _free_distance(self, v: float, w: float) -> Tuple[Optional[float], Optional[int]]:
        """Arc length along the commanded path before the footprint touches an obstacle."""
        cfg = self.cfg
        xs, ys = self._obstacles()
        if xs.size == 0:
            return None, None
        direction = 1.0 if v > 0 else -1.0
        horizon = max(cfg.ttc_warn * abs(v), 0.6)
        horizon = min(horizon, self.map.max_range)
        step = 0.02
        s = np.arange(0.0, horizon + step, step)
        kappa = w / v  # curvature, signed (direction handled by s sign below)
        signed = s * direction
        if abs(kappa) < 1e-4:
            px, py, th = signed, np.zeros_like(s), np.zeros_like(s)
        else:
            th = kappa * signed
            px = np.sin(th) / kappa
            py = (1.0 - np.cos(th)) / kappa
        # Leading edge of the body (front when forward, rear when reversing).
        lead = cfg.front_m * direction
        fx = px + lead * np.cos(th)
        fy = py + lead * np.sin(th)
        r = cfg.half_width_m + cfg.margin_m
        # Only obstacles on the side we are moving toward can be hit.
        ahead = (xs * direction) > -0.05
        xs, ys = xs[ahead], ys[ahead]
        if xs.size == 0:
            return None, None
        dx = xs[None, :] - fx[:, None]
        dy = ys[None, :] - fy[:, None]
        hit = (dx * dx + dy * dy) <= r * r
        rows = np.nonzero(hit.any(axis=1))[0]
        if rows.size == 0:
            return None, None
        i = int(rows[0])
        d_free = float(s[i])
        j = int(np.nonzero(hit[i])[0][0])
        dist = math.hypot(xs[j], ys[j])
        return d_free, self.map.ring_of_distance(dist)

    def _side_warnings(self) -> List[str]:
        xs, ys = self._obstacles()
        if xs.size == 0:
            return []
        cfg = self.cfg
        alongside = (xs > -cfg.front_m) & (xs < cfg.front_m)
        out = []
        if np.any(alongside & (ys > 0) & (ys < cfg.half_width_m + cfg.side_warn_m)):
            out.append("SIDE_LEFT")
        if np.any(alongside & (ys < 0) & (ys > -(cfg.half_width_m + cfg.side_warn_m))):
            out.append("SIDE_RIGHT")
        return out
