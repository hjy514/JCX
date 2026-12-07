#!/usr/bin/env python3

import math
import unittest

from vehicle_can.motion import PlanarIntegrator, normalize_angle


class MotionTest(unittest.TestCase):
    def test_straight_forward_and_reverse(self):
        integrator = PlanarIntegrator()
        pose = integrator.step(2.0, 0.0, 3.0)
        self.assertAlmostEqual(pose.x, 6.0)
        self.assertAlmostEqual(pose.y, 0.0)

        pose = integrator.step(-1.0, 0.0, 2.0)
        self.assertAlmostEqual(pose.x, 4.0)
        self.assertAlmostEqual(pose.y, 0.0)

    def test_turn_uses_middle_heading(self):
        integrator = PlanarIntegrator()
        pose = integrator.step(2.0, math.pi / 2.0, 1.0)
        expected = math.sqrt(2.0)
        self.assertAlmostEqual(pose.x, expected)
        self.assertAlmostEqual(pose.y, expected)
        self.assertAlmostEqual(pose.yaw, math.pi / 2.0)

    def test_angle_normalization_and_reset(self):
        self.assertAlmostEqual(normalize_angle(3.0 * math.pi), -math.pi)
        integrator = PlanarIntegrator()
        integrator.step(1.0, 1.0, 1.0)
        integrator.reset()
        self.assertEqual(integrator.pose.x, 0.0)
        self.assertEqual(integrator.pose.y, 0.0)
        self.assertEqual(integrator.pose.yaw, 0.0)


if __name__ == "__main__":
    unittest.main()
