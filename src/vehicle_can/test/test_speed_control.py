#!/usr/bin/env python3

import unittest

from vehicle_can.speed_control import (
    SpeedControlError,
    SpeedControllerConfig,
    SpeedPIController,
)


def config(**overrides):
    values = {
        "target_acceleration_limit_kph_s": 1.0,
        "target_deceleration_limit_kph_s": 2.0,
        "speed_deadband_kph": 0.5,
        "throttle_kp": 2.0,
        "throttle_ki": 0.0,
        "throttle_integral_limit": 10.0,
        "maximum_throttle_percent": 5.0,
        "brake_kp": 3.0,
        "brake_ki": 0.0,
        "brake_integral_limit": 10.0,
        "maximum_brake_percent": 20.0,
    }
    values.update(overrides)
    return SpeedControllerConfig.from_mapping(values)


class SpeedPIControllerTest(unittest.TestCase):
    def test_target_is_rate_limited(self):
        controller = SpeedPIController(config())
        output = controller.step(5.0, 0.0, 1.0)
        self.assertEqual(output.limited_target_speed_kph, 1.0)
        self.assertGreater(output.throttle_percent, 0.0)
        self.assertEqual(output.brake_percent, 0.0)

        output = controller.step(0.0, 1.0, 0.25)
        self.assertEqual(output.limited_target_speed_kph, 0.5)

    def test_brake_and_throttle_are_mutually_exclusive(self):
        controller = SpeedPIController(config())
        controller.reset(3.0)
        accelerating = controller.step(3.0, 1.0, 0.05)
        self.assertGreater(accelerating.throttle_percent, 0.0)
        self.assertEqual(accelerating.brake_percent, 0.0)

        braking = controller.step(1.0, 5.0, 0.05)
        self.assertEqual(braking.throttle_percent, 0.0)
        self.assertGreater(braking.brake_percent, 0.0)

    def test_deadband_outputs_neither_pedal(self):
        controller = SpeedPIController(config())
        controller.reset(2.0)
        output = controller.step(2.0, 2.4, 0.05)
        self.assertEqual(output.mode, "DEADBAND")
        self.assertEqual(output.throttle_percent, 0.0)
        self.assertEqual(output.brake_percent, 0.0)

    def test_output_is_limited(self):
        controller = SpeedPIController(config())
        controller.reset(20.0)
        output = controller.step(20.0, 0.0, 0.05)
        self.assertEqual(output.throttle_percent, 5.0)

    def test_invalid_config_is_rejected(self):
        with self.assertRaises(SpeedControlError):
            config(maximum_throttle_percent=101.0)


if __name__ == "__main__":
    unittest.main()
