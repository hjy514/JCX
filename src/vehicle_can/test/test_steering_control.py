#!/usr/bin/env python3

import unittest

from vehicle_can.steering_control import (
    ArticulationPositionController,
    SteeringControlError,
    SteeringControllerConfig,
    articulation_angle_from_encoder,
)


def config(**overrides):
    values = {
        "kp_percent_per_deg": 1.0,
        "stop_deadband_deg": 0.3,
        "restart_error_deg": 0.8,
        "minimum_effective_percent": 30.0,
        "maximum_percent": 35.0,
        "maximum_target_left_deg": 35.0,
        "maximum_target_right_deg": -35.0,
        "actual_limit_left_deg": 38.0,
        "actual_limit_right_deg": -40.0,
        "command_sign": 1.0,
    }
    values.update(overrides)
    return SteeringControllerConfig.from_mapping(values)


class SteeringControlTest(unittest.TestCase):
    def test_real_encoder_calibration_and_zero_wrap(self):
        convert = lambda angle: articulation_angle_from_encoder(
            angle, center_deg=0.0, sign=-1.0, zero_deadband_deg=0.1
        )
        self.assertEqual(convert(0.0), 0.0)
        self.assertEqual(convert(359.95), 0.0)
        self.assertEqual(convert(0.05), 0.0)
        self.assertAlmostEqual(convert(321.68), 38.32)
        self.assertAlmostEqual(convert(40.52), -40.52)

    def test_positive_error_commands_left_at_minimum_effective_output(self):
        output = ArticulationPositionController(config()).step(5.0, 0.0)
        self.assertEqual(output.mode, "LEFT")
        self.assertGreaterEqual(output.steering_percent, 30.0)

    def test_negative_error_commands_right(self):
        output = ArticulationPositionController(config()).step(-5.0, 0.0)
        self.assertEqual(output.mode, "RIGHT")
        self.assertLessEqual(output.steering_percent, -30.0)

    def test_stop_and_restart_hysteresis_prevents_chatter(self):
        controller = ArticulationPositionController(config())
        self.assertTrue(controller.step(2.0, 0.0).active)
        self.assertFalse(controller.step(2.0, 1.8).active)
        self.assertFalse(controller.step(2.0, 1.4).active)
        self.assertTrue(controller.step(2.0, 1.1).active)

    def test_target_and_actual_limits(self):
        controller = ArticulationPositionController(config())
        output = controller.step(50.0, 0.0)
        self.assertEqual(output.limited_target_deg, 35.0)
        output = controller.step(35.0, 38.1)
        # The target clamp only permits motion back from the measured limit.
        self.assertLess(output.steering_percent, 0.0)
        output = controller.step(-50.0, 0.0)
        self.assertEqual(output.limited_target_deg, -35.0)

    def test_invalid_percent_range_is_rejected(self):
        with self.assertRaises(SteeringControlError):
            config(maximum_percent=20.0)


if __name__ == "__main__":
    unittest.main()
