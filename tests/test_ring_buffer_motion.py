"""Regression test: ego motion must clear the leading edge, not the cells under the vehicle."""
import os
import sys
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "src"))

from ring_buffer import MultiLevelRingBuffer  # noqa: E402


class EgoMotionClearing(unittest.TestCase):
    def setUp(self):
        self.mlrb = MultiLevelRingBuffer()
        self.soa = self.mlrb.rings[0]

    def _mark(self, x, y):
        _, _, idx = self.mlrb.point_to_cell(x, y, 0)
        self.soa.confidence[idx] = 5.0
        return idx

    def test_forward_motion_keeps_nearby_cells(self):
        near = self._mark(0.5, 0.0)          # 0.5 m ahead
        far_edge = self._mark(-9.98, 0.0)    # last column behind -> becomes the new front edge
        self.mlrb.update_ego_motion(0.05, 0.0)  # one 5 cm cell forward
        self.assertEqual(self.soa.confidence[near], 5.0)
        self.assertEqual(self.soa.confidence[far_edge], 0.0)

    def test_backward_motion_clears_far_front_edge(self):
        near = self._mark(0.0, 0.0)
        edge = self._mark(9.97, 0.0)          # last column in front wraps in behind
        self.mlrb.update_ego_motion(-0.05, 0.0)
        self.assertEqual(self.soa.confidence[near], 5.0)
        self.assertEqual(self.soa.confidence[edge], 0.0)

    def test_large_jump_clears_everything(self):
        self._mark(1.0, 1.0)
        self.mlrb.update_ego_motion(50.0, 0.0)
        self.assertEqual(float(self.soa.confidence.max()), 0.0)


if __name__ == "__main__":
    unittest.main()
