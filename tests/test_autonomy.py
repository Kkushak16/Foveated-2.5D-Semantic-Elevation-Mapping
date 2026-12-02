"""Unit tests for python/autonomy (run: python -m unittest discover -s tests -v)."""

import math
import os
import struct
import sys
import tempfile
import time
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "python"))

from autonomy import (EgoRingMap, RingGuardian, GuardianConfig, CameraRanger, SensorGate,  # noqa: E402
                      GpsFix, parse_nmea, haversine_m, bearing_deg, geohash_encode, geohash_center,
                      PlaceMemory, Navigator, parse_ld19_packets, ld_crc8, HeadingFusion,
                      enu_heading_from_compass)
from autonomy.navigation import VfhPlanner, nmea_checksum_ok  # noqa: E402


def nmea(body: str) -> str:
    c = 0
    for ch in body:
        c ^= ord(ch)
    return f"${body}*{c:02X}"


class RingMapTests(unittest.TestCase):
    def test_profiles_match_master_context(self):
        car = EgoRingMap("car").specs
        self.assertEqual([(s.min_range, s.max_range, s.cell) for s in car],
                         [(0.0, 10.0, 0.05), (10.0, 30.0, 0.15), (30.0, 100.0, 0.5)])
        self.assertEqual([s.grid for s in car], [400, 400, 400])

    def test_insert_and_query_roundtrip_with_rotation(self):
        m = EgoRingMap("rover")
        m.set_pose(3.0, -2.0, math.radians(90))
        m.insert_hits(np.array([[1.0, 0.0]]), np.array([1.0]))
        obs = m.obstacles_body(min_score=0.1)
        self.assertEqual(obs["x"].size, 1)
        self.assertAlmostEqual(obs["x"][0], 1.0, delta=0.05)
        self.assertAlmostEqual(obs["y"][0], 0.0, delta=0.05)

    def test_moving_keeps_cells_under_vehicle_and_clears_leading_edge(self):
        m = EgoRingMap("rover")
        m.insert_hits(np.array([[0.5, 0.0]]), np.array([1.0]))  # just ahead, ring 0
        ring0 = m.rings[0]
        # Plant junk at the far edge cell that will scroll in when moving +x by 4 cells.
        h = ring0.g // 2
        edge_wx = ring0.ox + h + 1
        edge_idx = (edge_wx % ring0.g) * ring0.g + (ring0.oy % ring0.g)
        ring0.occ[edge_idx], ring0.conf[edge_idx], ring0.cls[edge_idx] = 1.0, 5.0, 0
        m.set_pose(0.08, 0.0, 0.0)  # 4 cells of 2 cm
        obs = m.obstacles_body(min_score=0.1)
        # The obstacle we saw is still there (now 0.42 m ahead in the body frame)...
        self.assertTrue(np.any(np.abs(obs["x"] - 0.42) < 0.03))
        # ...and the stale far-edge cell was cleared.
        self.assertEqual(ring0.conf[edge_idx], 0.0)

    def test_decay_forgets_unobserved_cells(self):
        m = EgoRingMap("rover", decay_rate=1.0)
        m.insert_hits(np.array([[0.6, 0.0]]), np.array([1.0]))
        s0 = m.obstacles_body(min_score=0.0)["score"].max()
        m.decay(0.5)
        s1 = m.obstacles_body(min_score=0.0)["score"].max()
        self.assertLess(s1, s0)
        for _ in range(40):
            m.decay(0.5)
        self.assertEqual(m.obstacles_body(min_score=0.0)["x"].size, 0)

    def test_free_rays_clear_old_obstacle(self):
        m = EgoRingMap("rover")
        m.insert_hits(np.array([[1.0, 0.0]]), np.array([1.0]))
        before = m.obstacles_body(min_score=0.0)["score"].max()
        for _ in range(5):
            m.insert_free_rays(np.array([[3.0, 0.0]]))
        after = m.obstacles_body(min_score=0.0, max_range=1.2)["score"].max()
        self.assertLess(after, before * 0.3)


class GuardianTests(unittest.TestCase):
    def make(self, obstacle_x=None, obstacle_y=0.0):
        m = EgoRingMap("rover")
        if obstacle_x is not None:
            pts = np.array([[obstacle_x, obstacle_y + dy] for dy in np.linspace(-0.1, 0.1, 5)])
            for _ in range(3):
                m.insert_hits(pts, np.ones(len(pts)))
        g = RingGuardian(m, GuardianConfig())
        return g

    def test_clear_path_passes_through(self):
        g = self.make()
        self.assertEqual(g.filter(1.0, 1.0), (1.0, 1.0))
        self.assertEqual(g.state["zone"], "CLEAR")

    def test_close_obstacle_triggers_aeb(self):
        g = self.make(0.35)
        l, r = g.filter(1.0, 1.0)
        self.assertEqual((l, r), (0.0, 0.0))
        self.assertEqual(g.state["zone"], "BRAKE")
        self.assertEqual(g.state["ring"], 0)
        self.assertEqual(g.counters["aeb"], 1)

    def test_mid_range_obstacle_caps_speed(self):
        g = self.make(1.0)
        l, r = g.filter(1.0, 1.0)
        self.assertEqual(g.state["zone"], "CAUTION")
        self.assertTrue(0.0 < l < 1.0 and l == r)
        # Capped speed keeps TTC at the caution threshold.
        v = l * g.cfg.max_speed_mps
        self.assertGreaterEqual(g.state["d_free_m"] / v, g.cfg.ttc_caution - 1e-6)

    def test_reversing_away_is_allowed(self):
        g = self.make(0.35)
        self.assertEqual(g.filter(-0.5, -0.5), (-0.5, -0.5))

    def test_turning_away_from_offset_obstacle(self):
        g = self.make(0.45, obstacle_y=0.12)  # slightly left
        l, r = g.filter(0.9, 0.3)              # curving right
        self.assertGreater(l, 0.0)

    def test_deadman_cancels_unrefreshed_manual_command(self):
        g = self.make()
        g.filter(0.5, 0.5, "manual")
        self.assertFalse(g.deadman_expired(time.time()))
        self.assertTrue(g.deadman_expired(time.time() + 1.0))

    def test_stale_perception_stops_autopilot_and_limps_manual(self):
        g = self.make()
        g.sensor_fresh = lambda: False
        self.assertEqual(g.filter(1.0, 1.0, "auto"), (0.0, 0.0))
        self.assertEqual(g.filter(1.0, 1.0, "manual"), (0.4, 0.4))


class PerceptionTests(unittest.TestCase):
    def test_ground_contact_range(self):
        cam = CameraRanger(hfov_deg=60, height_m=0.12, pitch_deg=0.0, mount_x_m=0.0)
        w, h = 640, 480
        fx, cx, cy = cam.intrinsics(w, h)
        true_d = 1.5
        v_bottom = cy + fx * cam.height_m / true_d
        r = cam.box_range([300, v_bottom - 60, 40, 60], "unknown-object", w, h)
        self.assertAlmostEqual(r["range_m"], true_d, delta=0.02)
        self.assertEqual(r["method"], "ground")

    def test_size_method_is_used_when_box_touches_bottom(self):
        cam = CameraRanger(hfov_deg=60)
        w, h = 640, 480
        fx, _, _ = cam.intrinsics(w, h)
        bh = 1.5 * fx / 4.0  # a car 4 m away
        r = cam.box_range([200, h - bh, 200, bh], "car", w, h)
        self.assertAlmostEqual(r["range_m"], 4.0, delta=0.05)

    def test_bearing_sign_left_is_positive(self):
        cam = CameraRanger()
        r = cam.box_range([10, 300, 60, 100], "person", 640, 480)
        self.assertGreater(r["bearing_rad"], 0)
        self.assertGreater(r["y"], 0)

    def test_gates_are_independent(self):
        a, b = SensorGate("camera"), SensorGate("lidar")
        a.update_lidar(0)
        b.update_lidar(360)
        self.assertLess(a.value, 0.2)
        self.assertGreater(b.value, 0.9)  # not normalised against each other

    def test_ld19_packet_parse(self):
        dists = list(range(1000, 1012))
        body = struct.pack("<BBHH", 0x54, 0x2C, 3600, 1000)
        for d in dists:
            body += struct.pack("<HB", d, 200)
        body += struct.pack("<HH", 2100, 0)
        pkt = body + bytes([ld_crc8(body)])
        buf = bytearray(b"\x00\x01" + pkt)
        pts = parse_ld19_packets(buf)
        self.assertEqual(len(pts), 12)
        self.assertAlmostEqual(pts[0][0], 10.0)
        self.assertAlmostEqual(pts[-1][0], 21.0)
        self.assertAlmostEqual(pts[0][1], 1.0)
        bad = bytearray(pkt[:-1] + bytes([pkt[-1] ^ 0xFF]))
        self.assertEqual(parse_ld19_packets(bad), [])


class NavigationTests(unittest.TestCase):
    def test_nmea_gga_and_rmc(self):
        fix = GpsFix()
        gga = nmea("GPGGA,123519,2711.1800,N,07801.2600,E,1,08,0.9,545.4,M,46.9,M,,")
        self.assertTrue(nmea_checksum_ok(gga))
        self.assertTrue(parse_nmea(gga, fix))
        self.assertAlmostEqual(fix.lat, 27.186, places=3)
        self.assertAlmostEqual(fix.lon, 78.021, places=3)
        self.assertEqual(fix.sats, 8)
        rmc = nmea("GPRMC,123520,A,2711.1810,N,07801.2610,E,1.0,45.0,230394,,")
        self.assertTrue(parse_nmea(rmc, fix))
        self.assertAlmostEqual(fix.course_deg, 45.0)
        self.assertAlmostEqual(fix.speed_mps, 0.514, places=2)
        self.assertFalse(parse_nmea(gga[:-1] + "0", GpsFix()))  # bad checksum

    def test_geodesy(self):
        self.assertAlmostEqual(haversine_m(0, 0, 0, 1), 111195, delta=5)
        self.assertAlmostEqual(bearing_deg(0, 0, 1, 0), 0.0, places=3)
        self.assertAlmostEqual(bearing_deg(0, 0, 0, 1), 90.0, places=3)
        self.assertAlmostEqual(enu_heading_from_compass(90.0), 0.0)

    def test_geohash(self):
        self.assertEqual(geohash_encode(57.64911, 10.40744, 11), "u4pruydqqvj")
        lat, lon = geohash_center("u4pruydqqvj")
        self.assertAlmostEqual(lat, 57.64911, places=4)
        self.assertAlmostEqual(lon, 10.40744, places=4)

    def test_vfh_steers_around_obstacle_ahead(self):
        m = EgoRingMap("rover")
        pts = np.array([[0.8, y] for y in np.linspace(-0.25, 0.25, 11)])
        for _ in range(3):
            m.insert_hits(pts, np.ones(len(pts)))
        heading, clearance, dbg = VfhPlanner().choose(m, 0.0)
        self.assertIsNotNone(heading)
        self.assertGreater(abs(math.degrees(heading)), 15)

    def test_navigator_advances_waypoints_and_arrives(self):
        nav = Navigator(EgoRingMap("rover"))
        nav.set_mission([{"lat": 27.0, "lon": 78.0}, {"lat": 27.0001, "lon": 78.0}], arrival_radius_m=3)
        nav.start()
        fix = GpsFix(lat=27.0, lon=78.0, t=time.time())
        nav.step(fix, 0.0)
        self.assertEqual(nav.mission.index, 1)
        fix.lat, fix.t = 27.0001, time.time()
        nav.step(fix, 0.0)
        self.assertEqual(nav.mission.state, "ARRIVED")

    def test_navigator_waits_without_fix(self):
        nav = Navigator(EgoRingMap("rover"))
        nav.set_mission([{"lat": 27.0, "lon": 78.0}])
        nav.start()
        self.assertEqual(nav.step(GpsFix(), 0.0), (0.0, 0.0))
        self.assertEqual(nav.mission.state, "NO_FIX")

    def test_encoder_odometry_straight_and_turn(self):
        from autonomy import Odometry
        o = Odometry(track_m=0.15)
        t = time.time() - 10.0  # samples from 10 s ago
        o.apply_encoders(0, 0, 20, 0.065, now=t)
        o.apply_encoders(20, 20, 20, 0.065, now=t + 1.0)      # one wheel turn, both sides
        self.assertAlmostEqual(o.x, math.pi * 0.065, places=4)
        self.assertEqual(o.source, "commands")                # timestamps are in the past
        x0 = o.x
        o.step(time.time())                                   # stale encoders -> command mode, no motion
        self.assertAlmostEqual(o.x, x0, places=6)
        o.apply_encoders(10, 30, 20, 0.065, now=t + 2.0)     # right wheel faster -> turn left
        self.assertGreater(o.yaw, 0)

    def test_heading_from_gps_track(self):
        hf = HeadingFusion()
        fix = GpsFix(lat=27.0, lon=78.0, accuracy_m=1.0, t=time.time())
        hf.observe_gps_track(fix, 0.0)
        fix.lat, fix.t = 27.0 + 5 / 111195.0, time.time()  # 5 m north
        hf.observe_gps_track(fix, 0.0)
        self.assertTrue(hf.known)
        self.assertAlmostEqual(math.degrees(hf.yaw_enu(0.0)), 90.0, delta=1.0)  # north = +90° ENU


class MemoryTests(unittest.TestCase):
    def test_save_forget_recall_cycle(self):
        with tempfile.TemporaryDirectory() as d:
            m = EgoRingMap("rover")
            mem = PlaceMemory(m, d)
            fix = GpsFix(lat=27.18, lon=78.02, t=time.time())
            mem.update(fix)
            pts = np.array([[1.0, 0.2], [3.0, -1.0]])
            for _ in range(4):
                m.insert_hits(pts, np.ones(2))
            key = mem.current_key
            self.assertTrue(key.startswith("gh:"))
            self.assertGreater(mem.save(key, fix), 0)
            # Forget it from RAM (as decay would) ...
            for r in m.rings:
                r.clear(np.arange(r.g * r.g))
            self.assertEqual(m.obstacles_body(min_score=0.0)["x"].size, 0)
            # ... and recall: cells return, flagged as memory, with capped confidence.
            n = mem.recall(key, fix)
            self.assertGreater(n, 0)
            obs = m.obstacles_body(min_score=0.0)
            self.assertTrue(np.all(obs["mem"]))
            self.assertTrue(all(r.conf.max() <= mem.recall_cap + 1e-6 for r in m.rings))
            # Export -> forget -> import restores the tile.
            blob = mem.export_tile(key)
            self.assertEqual(mem.forget(key), 1)
            self.assertEqual(mem.list_tiles(), [])
            info = mem.import_tile(blob, fix)
            self.assertEqual(info["key"], key)
            self.assertEqual(len(mem.list_tiles()), 1)

    def test_bad_keys_are_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            mem = PlaceMemory(EgoRingMap("rover"), d)
            with self.assertRaises(ValueError):
                mem.export_tile("../../etc/passwd")
            self.assertEqual(mem.forget("gh:../../x"), 0)


if __name__ == "__main__":
    unittest.main()
