"""Synthetic laser returns for the velocity guard, runnable without ROS."""
import math
from pathlib import Path
import sys
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
from avoidance import CrossingGuard, clusters, rotation, swept_scale  # noqa: E402


def surface(x, y):
    angle = np.linspace(-1.25, 1.25, 26)
    return np.column_stack((x-.29*np.cos(angle), y+.29*np.sin(angle)))


class GuardTests(unittest.TestCase):
    def test_static_object_with_robot_moving_and_turning(self):
        guard = CrossingGuard()
        for t in np.arange(0, 3, .1):
            pose = (.4*t, -.1*t, .15*t)
            scan = (surface(2, .8)-pose[:2]) @ rotation(pose[2])
            guard.observe(t, scan, pose)
            self.assertFalse(guard.yielding(t))

    def test_yield_on_both_sides_and_resume(self):
        for side in (-1, 1):
            guard = CrossingGuard()
            for t in np.arange(0, 4, .1):
                guard.observe(t, surface(1.75, side*(1.55-.5*min(t, 3))), (0, 0, 0))
            self.assertTrue(guard.yielding(4))
            for t in np.arange(4., 12., .1):
                guard.observe(t, surface(1.75, -side*.5*(t-4)), (0, 0, 0))
            self.assertFalse(guard.yielding(12))

    def test_receding_outside_lane(self):
        guard = CrossingGuard()
        for t in np.arange(0., 2., .1):
            guard.observe(t, surface(1.8, 1.5+t*.7), (0, 0, 0))
        self.assertFalse(guard.yielding(2))

    def test_distant_crossing_stays_latched_through_pause(self):
        guard = CrossingGuard()
        for t in np.arange(0., 15., .1):
            y = max(0., 3.45-.5*t) - .5*max(0., t-9.4)
            guard.observe(t, surface(3.5, y), (0, 0, 0))
            if 1. <= t <= 11:
                self.assertTrue(guard.yielding(t), t)
        self.assertFalse(guard.yielding(15))

    def test_angular_wrap_and_sparse_scan(self):
        points = surface(-2., 0.)
        scan = np.vstack((points[13:], surface(2., .5), points[:13]))
        self.assertEqual(len(clusters(scan)), 2)
        self.assertFalse(clusters(points[:3]))

    def test_long_stationary_blockage_returns_to_planner(self):
        guard = CrossingGuard()
        for t in np.arange(0., 12., .1):
            guard.observe(t, surface(1.8, max(0., 1.5-.5*t)), (0, 0, 0))
            if 2. < t < 5.5:
                self.assertTrue(guard.yielding(t))
        self.assertFalse(guard.yielding(12.))

    def test_swept_box(self):
        def scale(point, v, w):
            return swept_scale(np.array([point]), v, 0., w, .56, .28)
        self.assertEqual(scale((.68, 0), .4, 0), 0.)
        self.assertEqual(scale((.68, 0), -.4, 0), 1.)
        self.assertLess(scale((.45, .47), 0., .80), 1.)
        self.assertEqual(scale((1.1, .95), .4, .3), 1.)
        self.assertEqual(scale((0, -.5), .35, 0), 1.)

    def test_reset(self):
        guard = CrossingGuard()
        for t in np.arange(4., 5., .1):
            guard.observe(t, surface(1.75, 1.5-.5*(t-4)), (0, 0, 0))
        self.assertTrue(guard.yielding(5))
        guard.observe(0., np.empty((0, 2)), (0, 0, math.pi))
        self.assertFalse(guard.yielding(0))


if __name__ == '__main__':
    unittest.main()
