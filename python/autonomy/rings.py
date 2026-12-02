"""
rings.py — Ego-centric 3-ring occupancy map for the live rover / vehicle.

This is the same Concentric Multi-Level Ring Buffer (MLRB) idea as
src/ring_buffer.py + src/grid_engine.py, specialised for the live safety and
navigation loop:

  * 3 concentric rings, each with its own cell size (fine near, coarse far).
  * Each ring is a 2D circular buffer, world-anchored: a world cell (wx, wy)
    lives at buffer index (wx mod g, wy mod g). Moving the vehicle only moves
    the window; nothing is copied. Only the strip of cells that scrolls into
    view at the LEADING edge is cleared (O(strip), not O(grid)).
  * Per cell: occupancy evidence `occ` (0..1), temporal confidence `conf`
    (accumulates on observation, decays exponentially when not re-observed,
    faster at higher speed: lambda = base * (1 + k * v)), and a semantic class.
  * The safety score of a cell is occ * min(1, conf / conf_ref): stale cells
    contribute less even if their last geometry looked dangerous, exactly the
    "score = base_score * mean_confidence" rule from 00_master_context.md.

Coordinate conventions (REP-103):
  body frame  : x forward, y left, metres
  world frame : local ENU-like plane, metres (odometry or GPS-anchored)
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass
from typing import Dict, List, Optional

import numpy as np


@dataclass(frozen=True)
class RingSpec:
    level: int
    min_range: float  # metres (inclusive)
    max_range: float  # metres (exclusive)
    cell: float       # metres per cell

    @property
    def grid(self) -> int:
        """Cells per side: the ring's window must cover +/- max_range."""
        g = int(math.ceil(2.0 * self.max_range / self.cell))
        return g + (g % 2)


# Same 3-ring structure, two scales.
#  car   : the spec from 00_master_context.md (road vehicle, 10/30/100 m).
#  rover : the same rings scaled to a small robot whose camera/LiDAR sees
#          ~0-20 m and whose stopping distance is centimetres.
RING_PROFILES: Dict[str, List[RingSpec]] = {
    "car": [
        RingSpec(0, 0.0, 10.0, 0.05),
        RingSpec(1, 10.0, 30.0, 0.15),
        RingSpec(2, 30.0, 100.0, 0.50),
    ],
    "rover": [
        RingSpec(0, 0.0, 1.5, 0.02),
        RingSpec(1, 1.5, 5.0, 0.05),
        RingSpec(2, 5.0, 20.0, 0.20),
    ],
}

# Semantic classes stored per cell (kept compatible with src/grid_engine.py:
# 0 static, 1 dynamic, 2 pole/wall, 3 other; -1 unobserved).
CLS_UNOBSERVED, CLS_STATIC, CLS_DYNAMIC, CLS_POLE, CLS_OTHER = -1, 0, 1, 2, 3


class _Ring:
    __slots__ = ("spec", "g", "occ", "conf", "cls", "mem", "ox", "oy")

    def __init__(self, spec: RingSpec):
        self.spec = spec
        self.g = spec.grid
        n = self.g * self.g
        self.occ = np.zeros(n, dtype=np.float32)
        self.conf = np.zeros(n, dtype=np.float32)
        self.cls = np.full(n, CLS_UNOBSERVED, dtype=np.int8)
        self.mem = np.zeros(n, dtype=bool)  # True = value came from place memory (recalled)
        self.ox = 0  # ego cell index (world) along x
        self.oy = 0

    def clear(self, idx: np.ndarray) -> None:
        self.occ[idx] = 0.0
        self.conf[idx] = 0.0
        self.cls[idx] = CLS_UNOBSERVED
        self.mem[idx] = False


class EgoRingMap:
    """3-ring, world-anchored, ego-windowed occupancy + confidence map."""

    def __init__(self, profile: str = "rover", decay_rate: float = 0.35,
                 speed_k: float = 0.6, conf_max: float = 6.0, conf_ref: float = 2.0):
        if profile not in RING_PROFILES:
            raise ValueError(f"unknown ring profile {profile!r}")
        self.profile = profile
        self.specs = RING_PROFILES[profile]
        self.rings = [_Ring(s) for s in self.specs]
        self.decay_rate = decay_rate  # 1/s at standstill
        self.speed_k = speed_k        # extra decay per m/s of ego speed
        self.conf_max = conf_max
        self.conf_ref = conf_ref
        self.pose = np.array([0.0, 0.0, 0.0])  # world x, y, yaw
        self.updated_at = 0.0

    # ── geometry ──────────────────────────────────────────────────────────
    @property
    def max_range(self) -> float:
        return self.specs[-1].max_range

    def ring_of_distance(self, d: float) -> int:
        for s in self.specs:
            if d < s.max_range:
                return s.level
        return self.specs[-1].level

    def set_pose(self, x: float, y: float, yaw: float) -> None:
        """Move the ego window. Clears only cells that scroll in at the leading edge."""
        self.pose[:] = (x, y, yaw)
        for ring in self.rings:
            c = ring.spec.cell
            nx, ny = int(math.floor(x / c)), int(math.floor(y / c))
            dx, dy = nx - ring.ox, ny - ring.oy
            if dx == 0 and dy == 0:
                continue
            g, h = ring.g, ring.g // 2
            if abs(dx) >= g or abs(dy) >= g:
                ring.clear(np.arange(g * g))
            else:
                # Columns entering along x: world cells beyond the old window edge.
                if dx:
                    if dx > 0:
                        cols = np.arange(ring.ox + h, ring.ox + h + dx)
                    else:
                        cols = np.arange(ring.ox - h + dx, ring.ox - h)
                    u = np.mod(cols, g)
                    ring.clear((u[:, None] * g + np.arange(g)[None, :]).ravel())
                if dy:
                    if dy > 0:
                        rows = np.arange(ring.oy + h, ring.oy + h + dy)
                    else:
                        rows = np.arange(ring.oy - h + dy, ring.oy - h)
                    v = np.mod(rows, g)
                    ring.clear((np.arange(g)[:, None] * g + v[None, :]).ravel())
            ring.ox, ring.oy = nx, ny

    def body_to_world(self, pts_body: np.ndarray) -> np.ndarray:
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        out = np.empty_like(pts_body[:, :2], dtype=np.float64)
        out[:, 0] = x + c * pts_body[:, 0] - s * pts_body[:, 1]
        out[:, 1] = y + s * pts_body[:, 0] + c * pts_body[:, 1]
        return out

    def world_to_body(self, pts_world: np.ndarray) -> np.ndarray:
        x, y, yaw = self.pose
        c, s = math.cos(yaw), math.sin(yaw)
        dx, dy = pts_world[:, 0] - x, pts_world[:, 1] - y
        out = np.empty((pts_world.shape[0], 2), dtype=np.float64)
        out[:, 0] = c * dx + s * dy
        out[:, 1] = -s * dx + c * dy
        return out

    # ── updates ───────────────────────────────────────────────────────────
    def insert_hits(self, pts_body: np.ndarray, conf: np.ndarray,
                    cls: Optional[np.ndarray] = None, p_hit: float = 0.7) -> None:
        """Insert obstacle observations (body frame). conf = per-point trust 0..1."""
        if pts_body.size == 0:
            return
        conf = np.clip(np.asarray(conf, dtype=np.float32), 0.0, 1.0)
        if cls is None:
            cls = np.full(len(pts_body), CLS_STATIC, dtype=np.int8)
        dist = np.hypot(pts_body[:, 0], pts_body[:, 1])
        world = self.body_to_world(pts_body)
        for ring in self.rings:
            m = (dist >= ring.spec.min_range) & (dist < ring.spec.max_range)
            if not np.any(m):
                continue
            idx = self._world_to_idx(ring, world[m])
            c = conf[m]
            # Several points can land in one cell: keep the strongest per cell.
            order = np.argsort(c)
            idx, c, k = idx[order], c[order], cls[m][order]
            ring.occ[idx] = ring.occ[idx] + (1.0 - ring.occ[idx]) * (p_hit * c)
            ring.conf[idx] = np.minimum(ring.conf[idx] + c, self.conf_max)
            ring.cls[idx] = k
            ring.mem[idx] = False
        self.updated_at = time.time()

    def insert_free_rays(self, ends_body: np.ndarray, hit_margin: float = 0.08,
                         p_free: float = 0.35) -> None:
        """Clear evidence along LiDAR rays from the sensor to just before each hit.

        Each ring is sampled at its own resolution (step < cell) so no cell on a
        ray is skipped, while far rings stay cheap.
        """
        if ends_body.size == 0:
            return
        d = np.hypot(ends_body[:, 0], ends_body[:, 1])
        ok = d > 1e-6
        ends, d = ends_body[ok], d[ok]
        if ends.size == 0:
            return
        dirs = ends[:, :2] / d[:, None]
        d_free = np.minimum(d - hit_margin, self.max_range)
        for ring in self.rings:
            lo, hi = ring.spec.min_range, min(ring.spec.max_range, float(d_free.max()))
            if hi <= lo:
                continue
            step = ring.spec.cell * 0.7
            t = np.arange(max(lo, step), hi, step)
            if t.size == 0:
                continue
            valid = t[None, :] < d_free[:, None]
            if not np.any(valid):
                continue
            sx = (dirs[:, 0:1] * t[None, :])[valid]
            sy = (dirs[:, 1:2] * t[None, :])[valid]
            world = self.body_to_world(np.stack([sx, sy], axis=1))
            idx = np.unique(self._world_to_idx(ring, world))
            ring.occ[idx] *= (1.0 - p_free)
            ring.conf[idx] = np.minimum(ring.conf[idx] + 0.5, self.conf_max)
            ring.mem[idx] = False

    def decay(self, dt: float, ego_speed: float = 0.0) -> None:
        lam = self.decay_rate * (1.0 + self.speed_k * abs(ego_speed))
        f = math.exp(-lam * max(0.0, dt))
        for ring in self.rings:
            ring.conf *= f
            dead = ring.conf < 0.05
            if np.any(dead & (ring.cls != CLS_UNOBSERVED)):
                ring.clear(np.nonzero(dead & (ring.cls != CLS_UNOBSERVED))[0])

    # ── queries ───────────────────────────────────────────────────────────
    def score(self, ring: _Ring) -> np.ndarray:
        return ring.occ * np.minimum(1.0, ring.conf / self.conf_ref)

    def obstacles_body(self, min_score: float = 0.25, max_range: Optional[float] = None):
        """Return obstacle cells in the body frame.

        Returns dict of arrays: x, y, score, ring, cls, mem (all length M).
        """
        xs, ys, sc, rg, cl, mm = [], [], [], [], [], []
        for ring in self.rings:
            s = self.score(ring)
            idx = np.nonzero((s > 0.0) & (s >= min_score))[0]
            if idx.size == 0:
                continue
            world = self._idx_to_world(ring, idx)
            body = self.world_to_body(world)
            if max_range is not None:
                keep = np.hypot(body[:, 0], body[:, 1]) <= max_range
                body, idx = body[keep], idx[keep]
            xs.append(body[:, 0]); ys.append(body[:, 1]); sc.append(s[idx])
            rg.append(np.full(idx.size, ring.spec.level, dtype=np.int8))
            cl.append(ring.cls[idx]); mm.append(ring.mem[idx])
        if not xs:
            z = np.zeros(0)
            return {"x": z, "y": z, "score": z, "ring": z.astype(np.int8),
                    "cls": z.astype(np.int8), "mem": z.astype(bool)}
        return {"x": np.concatenate(xs), "y": np.concatenate(ys),
                "score": np.concatenate(sc), "ring": np.concatenate(rg),
                "cls": np.concatenate(cl), "mem": np.concatenate(mm)}

    def export_cells(self, min_conf: float = 0.6):
        """Confident occupied cells in WORLD cell units, for place memory."""
        out = []
        for ring in self.rings:
            idx = np.nonzero((ring.conf >= min_conf) & (ring.occ >= 0.5))[0]
            if idx.size == 0:
                continue
            w = self._idx_to_world(ring, idx)
            out.append({"level": ring.spec.level, "cell": ring.spec.cell, "x": w[:, 0], "y": w[:, 1],
                        "occ": ring.occ[idx].copy(), "conf": ring.conf[idx].copy(),
                        "cls": ring.cls[idx].copy()})
        return out

    def import_cells(self, level: int, xw: np.ndarray, yw: np.ndarray, occ: np.ndarray,
                     conf: np.ndarray, cls: np.ndarray) -> int:
        """Seed remembered cells (world metres). Never overwrites fresher live data."""
        ring = self.rings[level]
        g, h = ring.g, ring.g // 2
        c = ring.spec.cell
        wx = np.floor(xw / c).astype(np.int64)
        wy = np.floor(yw / c).astype(np.int64)
        inside = (np.abs(wx - ring.ox) < h) & (np.abs(wy - ring.oy) < h)
        if not np.any(inside):
            return 0
        idx = np.mod(wx[inside], g) * g + np.mod(wy[inside], g)
        fresher = ring.conf[idx] >= conf[inside]
        idx = idx[~fresher]
        sel = np.nonzero(inside)[0][~fresher]
        ring.occ[idx] = occ[sel]
        ring.conf[idx] = conf[sel]
        ring.cls[idx] = cls[sel]
        ring.mem[idx] = True
        return int(idx.size)

    def memory_bytes(self) -> int:
        return sum(r.occ.nbytes + r.conf.nbytes + r.cls.nbytes + r.mem.nbytes for r in self.rings)

    # ── internals ─────────────────────────────────────────────────────────
    @staticmethod
    def _world_to_idx(ring: _Ring, world: np.ndarray) -> np.ndarray:
        c, g = ring.spec.cell, ring.g
        wx = np.floor(world[:, 0] / c).astype(np.int64)
        wy = np.floor(world[:, 1] / c).astype(np.int64)
        return np.mod(wx, g) * g + np.mod(wy, g)

    @staticmethod
    def _idx_to_world(ring: _Ring, idx: np.ndarray) -> np.ndarray:
        """Buffer index -> world metres of the cell centre nearest the ego window."""
        g, h, c = ring.g, ring.g // 2, ring.spec.cell
        u, v = idx // g, idx % g
        wx = ring.ox + np.mod(u - ring.ox + h, g) - h
        wy = ring.oy + np.mod(v - ring.oy + h, g) - h
        return np.stack([(wx + 0.5) * c, (wy + 0.5) * c], axis=1)
