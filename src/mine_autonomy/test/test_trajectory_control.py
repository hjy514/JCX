#!/usr/bin/env python3

import math
import unittest

from mine_autonomy.route import (
    GEAR_FORWARD,
    GEAR_REVERSE,
    RouteWaypoint,
    annotate_geometry,
)
from mine_autonomy.trajectory_control import (
    PurePursuitTrajectoryController,
    TrajectoryControlError,
    TrajectoryControllerConfig,
    VehiclePose,
    articulated_curvature,
    articulation_for_curvature,
)


def controller_config():
    return TrajectoryControllerConfig(
        front_length_m=1.8,
        rear_length_m=1.8,
        maximum_articulation_angle_deg=38.0,
        lookahead_minimum_m=1.5,
        lookahead_maximum_m=4.0,
        lookahead_speed_gain_s=0.6,
        goal_tolerance_m=0.5,
        slowdown_distance_m=3.0,
        minimum_tracking_speed_kph=0.8,
        maximum_lateral_error_m=2.0,
    )


def line_points(gear=GEAR_FORWARD, y=0.0):
    speed = 2.0
    points = [
        RouteWaypoint(float(index), y, speed, gear)
        for index in range(11)
    ]
    points[-1] = RouteWaypoint(10.0, y, 0.0, gear, stop=True)
    return annotate_geometry(points)


class TrajectoryControlTest(unittest.TestCase):
    def setUp(self):
        self.controller = PurePursuitTrajectoryController(controller_config())

    def test_articulation_curvature_round_trip(self):
        angle = math.radians(20.0)
        curvature = articulated_curvature(angle, 1.8, 1.8)
        recovered = articulation_for_curvature(
            curvature, 1.8, 1.8, math.radians(38.0)
        )
        self.assertAlmostEqual(recovered, angle, places=8)

    def test_straight_route_commands_zero_steering(self):
        output = self.controller.compute(
            line_points(), VehiclePose(0.0, 0.0, 0.0), 0.5
        )
        self.assertEqual(output.gear, GEAR_FORWARD)
        self.assertAlmostEqual(output.target_articulation_angle_deg, 0.0)
        self.assertGreater(output.target_speed_kph, 0.0)
        self.assertFalse(output.reached_goal)

    def test_offset_vehicle_steers_back_toward_path(self):
        output = self.controller.compute(
            line_points(), VehiclePose(0.0, 0.5, 0.0), 0.5
        )
        self.assertLess(output.target_articulation_angle_deg, 0.0)
        self.assertAlmostEqual(output.lateral_error_m, 0.5)

    def test_goal_outputs_zero_speed_and_steering(self):
        output = self.controller.compute(
            line_points(), VehiclePose(9.8, 0.0, 0.0), 0.1
        )
        self.assertTrue(output.reached_goal)
        self.assertEqual(output.target_speed_kph, 0.0)

    def test_reverse_straight_route_is_supported(self):
        output = self.controller.compute(
            line_points(GEAR_REVERSE),
            VehiclePose(0.0, 0.0, -math.pi),
            -0.5,
        )
        self.assertEqual(output.gear, GEAR_REVERSE)
        self.assertAlmostEqual(output.target_articulation_angle_deg, 0.0, places=6)

    def test_large_lateral_error_is_rejected(self):
        with self.assertRaises(TrajectoryControlError):
            self.controller.compute(
                line_points(), VehiclePose(0.0, 3.0, 0.0), 0.0
            )


if __name__ == "__main__":
    unittest.main()
