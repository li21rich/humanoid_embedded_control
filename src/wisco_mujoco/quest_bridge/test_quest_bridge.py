# SPDX-License-Identifier: MIT
# Copyright (c) 2026 the project authors
"""Unit tests for the bridge's safety gate. No ROS or network needed:
    python3 -m unittest -v test_quest_bridge
"""
import math
import unittest

import quest_bridge as qb


class Rec:
    def __init__(self):
        self.out = []

    def publish(self, pose, grip):
        self.out.append((pose, grip))

    @property
    def grip(self):
        return self.out[-1][1]


def fr(seq, x=0.0, grip=False, valid=True, t=None):
    return {"seq": seq, "t": seq / 72.0 if t is None else t, "valid": valid,
            "p": [x, 1.0, 0.0], "q": [0, 0, 0, 2], "grip": grip}


class GateTests(unittest.TestCase):
    def setUp(self):
        self.r = Rec()
        self.b = qb.Bridge(self.r)

    def feed(self, *frames):
        for i, f in enumerate(frames):
            self.b.frame(f, 100.0 + i * 0.01)

    def test_engage_and_release(self):
        self.feed(fr(0), fr(1, grip=True))
        self.assertTrue(self.r.grip)
        self.feed(fr(2))
        self.assertFalse(self.r.grip)

    def test_quaternion_is_normalised(self):
        self.feed(fr(0))
        self.assertAlmostEqual(math.sqrt(sum(v * v for v in self.r.out[-1][0][1])), 1.0)

    def test_speed_jump_blocks_until_regrip(self):
        self.feed(fr(0, grip=True), fr(1, grip=True))
        self.assertTrue(self.r.grip)
        self.feed(fr(2, x=0.5, grip=True))        # 0.5 m in 1/72 s
        self.assertFalse(self.r.grip)
        self.feed(fr(3, x=0.5, grip=True), fr(4, x=0.5, grip=True))
        self.assertFalse(self.r.grip)             # still held: stays blocked
        self.feed(fr(5, x=0.5))                    # release
        self.feed(fr(6, x=0.5, grip=True))         # press again
        self.assertTrue(self.r.grip)

    def test_lost_tracking_blocks(self):
        self.feed(fr(0, grip=True), fr(1, valid=False, grip=True))
        self.assertFalse(self.r.grip)
        self.feed(fr(2, grip=True))
        self.assertFalse(self.r.grip)

    def test_malformed_and_nonfinite_block(self):
        self.feed(fr(0, grip=True))
        self.b.frame({"seq": 1}, 100.5)
        self.assertFalse(self.r.grip)
        bad = fr(2, grip=True)
        bad["p"][0] = float("nan")
        self.b.frame(bad, 100.6)
        self.assertFalse(self.r.grip)

    def test_out_of_order_ignored(self):
        self.feed(fr(5, grip=True))
        n = len(self.r.out)
        self.b.frame(fr(3, grip=True), 100.1)
        self.assertEqual(len(self.r.out), n)

    def test_stale_watchdog_releases_grip(self):
        self.feed(fr(0, grip=True))
        self.assertTrue(self.r.grip)
        self.b.tick(self.b.last_rx + 1.0)
        self.assertFalse(self.r.grip)
        self.feed(fr(1, grip=True))               # data resumes, grip still held
        self.assertFalse(self.r.grip)

    def test_new_connection_requires_fresh_press(self):
        self.feed(fr(0, grip=True))
        self.b.reset_link()
        self.feed(fr(0, grip=True))
        self.assertFalse(self.r.grip)


if __name__ == "__main__":
    unittest.main()
