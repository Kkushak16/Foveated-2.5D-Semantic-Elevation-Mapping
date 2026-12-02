"""
memory.py — Place memory for the 3-ring map: remember, forget, recall.

Three tiers, like the rings themselves (fine/near -> coarse/far):

  HOT   the live EgoRingMap (RAM, ~1 MB). Unobserved cells decay and are
        forgotten in seconds; this is the master-context confidence decay.
  WARM  a small LRU of recently visited place tiles kept in RAM.
  COLD  compressed tiles on disk (results/place_memory/*.npz) — or on the
        user's own device: the website can download tiles and upload them
        again later ("send the data to the device, recall it when needed").

A place tile is keyed by geohash (precision 7 ~= 153 m x 153 m) when there is
a GPS fix, otherwise by a 25 m grid in the odometry frame (valid only for this
session, since odometry has no absolute reference).

Leaving a tile  -> its confident obstacle cells are saved (cold) and dropped
                   from RAM by normal decay ("forget when somewhere else").
Entering a tile -> any stored cells are recalled into the rings as a PRIOR:
                   confidence is aged (exp(-age/tau)) and capped, and marked
                   `mem` so the HUD can show them differently. Remembered cells
                   only ever ADD caution; remembered "free" space is never
                   stored, so stale memory can never make the rover less careful.
"""

from __future__ import annotations

import io
import json
import math
import os
import re
import threading
import time
from collections import OrderedDict
from typing import Dict, List, Optional, Tuple

import numpy as np

from .rings import EgoRingMap

_B32 = "0123456789bcdefghjkmnpqrstuvwxyz"
_KEY_RE = re.compile(r"^(gh:[0-9b-hjkmnp-z]{4,12}|odo:-?\d+_-?\d+)$")


def geohash_encode(lat: float, lon: float, precision: int = 7) -> str:
    lat_r, lon_r = [-90.0, 90.0], [-180.0, 180.0]
    out, bits, ch, even = [], 0, 0, True
    while len(out) < precision:
        rng, val = (lon_r, lon) if even else (lat_r, lat)
        mid = (rng[0] + rng[1]) / 2
        if val >= mid:
            ch = (ch << 1) | 1
            rng[0] = mid
        else:
            ch <<= 1
            rng[1] = mid
        even = not even
        bits += 1
        if bits == 5:
            out.append(_B32[ch])
            bits, ch = 0, 0
    return "".join(out)


def geohash_center(gh: str) -> Tuple[float, float]:
    lat_r, lon_r = [-90.0, 90.0], [-180.0, 180.0]
    even = True
    for c in gh:
        cd = _B32.index(c)
        for mask in (16, 8, 4, 2, 1):
            rng = lon_r if even else lat_r
            mid = (rng[0] + rng[1]) / 2
            if cd & mask:
                rng[0] = mid
            else:
                rng[1] = mid
            even = not even
    return (lat_r[0] + lat_r[1]) / 2, (lon_r[0] + lon_r[1]) / 2


class PlaceMemory:
    def __init__(self, ring_map: EgoRingMap, directory: str, precision: int = 7,
                 odo_tile_m: float = 25.0, warm_tiles: int = 8, max_disk_tiles: int = 500,
                 recall_tau_s: float = 3 * 24 * 3600.0, recall_cap: float = 1.5):
        self.map = ring_map
        self.dir = directory
        os.makedirs(self.dir, exist_ok=True)
        self.precision = precision
        self.odo_tile_m = odo_tile_m
        self.warm: "OrderedDict[str, dict]" = OrderedDict()
        self.warm_max = warm_tiles
        self.max_disk = max_disk_tiles
        self.recall_tau = recall_tau_s
        self.recall_cap = recall_cap  # recalled confidence never exceeds this (map conf_max is higher)
        self.current_key: Optional[str] = None
        self.enabled = True
        self.events: List[dict] = []
        self.lock = threading.Lock()

    # ── keys / frames ─────────────────────────────────────────────────────
    def key_for(self, world_xy: Tuple[float, float], fix=None) -> str:
        if fix is not None and getattr(fix, "valid", False):
            return "gh:" + geohash_encode(fix.lat, fix.lon, self.precision)
        ix = int(math.floor(world_xy[0] / self.odo_tile_m))
        iy = int(math.floor(world_xy[1] / self.odo_tile_m))
        return f"odo:{ix}_{iy}"

    @staticmethod
    def _anchor_world(key: str, fix, world_xy) -> Optional[Tuple[float, float]]:
        """World position of a geohash tile centre, using the current fix as the link."""
        if not key.startswith("gh:") or fix is None or not getattr(fix, "valid", False):
            return None
        clat, clon = geohash_center(key[3:])
        # Local equirectangular offset (fine within a few km).
        dn = math.radians(clat - fix.lat) * 6371008.8
        de = math.radians(clon - fix.lon) * 6371008.8 * math.cos(math.radians(fix.lat))
        return world_xy[0] + de, world_xy[1] + dn

    def _path(self, key: str) -> str:
        if not _KEY_RE.match(key):
            raise ValueError("bad tile key")
        return os.path.join(self.dir, key.replace(":", "_") + ".npz")

    # ── main tick ─────────────────────────────────────────────────────────
    def update(self, fix=None) -> Optional[dict]:
        """Call ~1 Hz. Handles leave/enter events."""
        if not self.enabled:
            return None
        world_xy = (float(self.map.pose[0]), float(self.map.pose[1]))
        key = self.key_for(world_xy, fix)
        if key == self.current_key:
            return None
        event = {"t": time.time(), "from": self.current_key, "to": key}
        if self.current_key:
            event["saved_cells"] = self.save(self.current_key, fix)
        event["recalled_cells"] = self.recall(key, fix)
        self.current_key = key
        self.events = (self.events + [event])[-20:]
        return event

    # ── save / recall ─────────────────────────────────────────────────────
    def save(self, key: str, fix=None) -> int:
        world_xy = (float(self.map.pose[0]), float(self.map.pose[1]))
        anchor = self._anchor_world(key, fix, world_xy) or (0.0, 0.0)
        cells = self.map.export_cells()
        if not cells:
            return 0
        arrays: Dict[str, np.ndarray] = {}
        total = 0
        for c in cells:
            lv = c["level"]
            # Store relative to the tile anchor so a GPS tile can be re-projected later.
            arrays[f"x{lv}"] = (c["x"] - anchor[0]).astype(np.float32)
            arrays[f"y{lv}"] = (c["y"] - anchor[1]).astype(np.float32)
            arrays[f"o{lv}"] = np.round(c["occ"] * 255).astype(np.uint8)
            arrays[f"c{lv}"] = np.round(np.minimum(c["conf"], 6.0) / 6.0 * 255).astype(np.uint8)
            arrays[f"k{lv}"] = c["cls"].astype(np.int8)
            total += len(c["x"])
        meta = {"key": key, "saved_at": time.time(), "profile": self.map.profile,
                "anchored": key.startswith("gh:") and fix is not None and fix.valid, "cells": total}
        arrays["meta"] = np.frombuffer(json.dumps(meta).encode(), dtype=np.uint8)
        with self.lock:
            np.savez_compressed(self._path(key), **arrays)
            self.warm[key] = {"meta": meta, "arrays": arrays}
            self.warm.move_to_end(key)
            while len(self.warm) > self.warm_max:
                self.warm.popitem(last=False)
            self._enforce_disk_budget()
        return total

    def _load(self, key: str) -> Optional[dict]:
        with self.lock:
            if key in self.warm:
                self.warm.move_to_end(key)
                return self.warm[key]
        path = self._path(key)
        if not os.path.exists(path):
            return None
        with np.load(path) as z:
            arrays = {k: z[k] for k in z.files}
        meta = json.loads(bytes(arrays["meta"]).decode())
        tile = {"meta": meta, "arrays": arrays}
        with self.lock:
            self.warm[key] = tile
            while len(self.warm) > self.warm_max:
                self.warm.popitem(last=False)
        os.utime(path, None)  # mark as recently used for the disk LRU
        return tile

    def recall(self, key: str, fix=None) -> int:
        tile = self._load(key)
        if tile is None:
            return 0
        meta, arrays = tile["meta"], tile["arrays"]
        if meta.get("profile") != self.map.profile:
            return 0
        world_xy = (float(self.map.pose[0]), float(self.map.pose[1]))
        if key.startswith("gh:"):
            anchor = self._anchor_world(key, fix, world_xy)
            if anchor is None or not meta.get("anchored"):
                return 0  # cannot place it without a GPS link
        else:
            anchor = (0.0, 0.0)  # odometry tiles are already in this session's frame
        age = max(0.0, time.time() - float(meta.get("saved_at", time.time())))
        fade = math.exp(-age / self.recall_tau)
        n = 0
        for lv in range(len(self.map.specs)):
            if f"x{lv}" not in arrays:
                continue
            conf = arrays[f"c{lv}"].astype(np.float32) / 255.0 * 6.0
            conf = np.minimum(conf * fade, self.recall_cap)
            n += self.map.import_cells(lv, arrays[f"x{lv}"] + anchor[0], arrays[f"y{lv}"] + anchor[1],
                                       arrays[f"o{lv}"].astype(np.float32) / 255.0, conf,
                                       arrays[f"k{lv}"])
        return n

    # ── management (API) ──────────────────────────────────────────────────
    def list_tiles(self) -> List[dict]:
        out = []
        for name in sorted(os.listdir(self.dir)):
            if not name.endswith(".npz"):
                continue
            key = name[:-4].replace("_", ":", 1)
            path = os.path.join(self.dir, name)
            info = {"key": key, "bytes": os.path.getsize(path), "warm": key in self.warm,
                    "last_used": os.path.getmtime(path), "current": key == self.current_key}
            if key.startswith("gh:"):
                info["center"] = geohash_center(key[3:])
            out.append(info)
        return out

    def export_tile(self, key: str) -> bytes:
        with open(self._path(key), "rb") as fh:
            return fh.read()

    def import_tile(self, data: bytes, fix=None) -> dict:
        with np.load(io.BytesIO(data)) as z:
            arrays = {k: z[k] for k in z.files}
        meta = json.loads(bytes(arrays["meta"]).decode())
        key = meta["key"]
        with open(self._path(key), "wb") as fh:
            fh.write(data)
        with self.lock:
            self.warm.pop(key, None)
        recalled = self.recall(key, fix) if key == self.current_key else 0
        return {"key": key, "cells": meta.get("cells"), "recalled_now": recalled}

    def forget(self, key: Optional[str] = None) -> int:
        """Delete one tile, or all tiles when key is None."""
        keys = [key] if key else [t["key"] for t in self.list_tiles()]
        n = 0
        for k in keys:
            with self.lock:
                self.warm.pop(k, None)
            try:
                os.remove(self._path(k))
                n += 1
            except (FileNotFoundError, ValueError):
                pass
        return n

    def _enforce_disk_budget(self) -> None:
        files = [os.path.join(self.dir, f) for f in os.listdir(self.dir) if f.endswith(".npz")]
        if len(files) <= self.max_disk:
            return
        files.sort(key=os.path.getmtime)
        for f in files[:len(files) - self.max_disk]:
            try:
                os.remove(f)
            except OSError:
                pass

    def state(self) -> dict:
        tiles = self.list_tiles()
        return {"enabled": self.enabled, "current": self.current_key, "tiles": len(tiles),
                "disk_bytes": sum(t["bytes"] for t in tiles), "warm": list(self.warm.keys()),
                "hot_bytes": self.map.memory_bytes(), "events": self.events[-5:]}
