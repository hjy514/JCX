#!/usr/bin/env python3

import os
import unittest

from vehicle_can.drive_protocol import (
    DriveCommandValues,
    DriveProtocol,
    GEAR_FORWARD,
    GEAR_NEUTRAL,
)
from vehicle_can.protocol import Protocol
from vehicle_can.virtual_vehicle import VirtualVehicleModel


class VirtualVehicleTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        root = os.path.join(os.path.dirname(__file__), "..")
        cls.drive_protocol = DriveProtocol.from_file(
            os.path.join(root, "config", "drive_control.yaml")
        )
        cls.receive_protocol = Protocol.from_file(
            os.path.join(root, "config", "vehicle.yaml")
        )

    def setUp(self):
        self.model = VirtualVehicleModel(self.drive_protocol)

    def test_twenty_percent_brake_produces_feedback_and_vcu_pressure(self):
        command = DriveCommandValues(
            enable=True,
            gear=GEAR_NEUTRAL,
            brake_percent=20.0,
        )
        state = self.model.step(command, 0.1)
        frames = self.model.frames(command, state)

        self.assertEqual(
            frames["drive_pedal_feedback"].data,
            bytes.fromhex("00 00 C8 00 00 00 00 00"),
        )
        feedback = self.receive_protocol.decode(
            0x18168011,
            frames["drive_pedal_feedback"].data,
            True,
            channel="can4",
        )
        self.assertEqual(feedback["drive_throttle_feedback"].value, 0.0)
        self.assertEqual(feedback["drive_brake_feedback"].value, 20.0)

        pressure = self.receive_protocol.decode(
            0x180480D2,
            frames["vcu_state_4"].data,
            True,
            channel="can3",
        )
        self.assertEqual(pressure["brake_pedal_pressure"].value, 40.0)
        self.assertEqual(pressure["steering_pump_pressure"].value, 80.0)

        parking = self.receive_protocol.decode(
            0x180180D2,
            frames["vcu_state_1"].data,
            True,
            channel="can3",
        )
        self.assertEqual(parking["parking_brake_valve"].value, 1)

    def test_forward_command_generates_vcu_and_control_feedback(self):
        command = DriveCommandValues(
            enable=True,
            gear=GEAR_FORWARD,
            steering_percent=30.0,
            throttle_percent=50.0,
        )
        state = self.model.step(command, 0.2)
        frames = self.model.frames(command, state)

        self.assertEqual(
            frames["drive_switch_feedback"].data,
            bytes.fromhex("00 00 00 02 00 00 00 00"),
        )
        self.assertEqual(
            frames["drive_joystick_feedback"].data,
            bytes.fromhex("B2 0C C4 09 C4 09 00 00"),
        )
        self.assertEqual(
            frames["drive_pedal_feedback"].data,
            bytes.fromhex("F4 01 00 00 00 00 00 00"),
        )

        vcu = self.receive_protocol.decode(
            0x180180D2,
            frames["vcu_state_1"].data,
            True,
            channel="can3",
        )
        self.assertEqual(vcu["travel_direction"].value, "F")
        self.assertEqual(vcu["manual_remote_status"].value, "REMOTE")
        self.assertEqual(vcu["key_position"].value, "ON")
        self.assertEqual(vcu["current_gear"].value, "1")
        self.assertEqual(vcu["parking_brake_valve"].value, 0)

        speed = self.receive_protocol.decode(
            0x180E80D2,
            frames["vcu_state_14"].data,
            True,
            channel="can3",
        )
        self.assertEqual(speed["vehicle_speed"].value, 1.0)

        tilt = self.receive_protocol.decode(
            0x111,
            frames["vehicle_inclinometer"].data,
            False,
            channel="can4",
        )
        self.assertAlmostEqual(tilt["vehicle_tilt_x"].value, 1.25)
        self.assertAlmostEqual(tilt["vehicle_tilt_y"].value, -0.75)

        encoder = self.receive_protocol.decode(
            0x18163011,
            frames["steering_encoder"].data,
            True,
            channel="can4",
        )
        self.assertGreater(encoder["steering_encoder_angle"].value, 180.0)
        self.assertGreater(state.articulation_angle_deg, 0.0)

    def test_articulated_motion_changes_pose_and_yaw(self):
        command = DriveCommandValues(
            enable=True,
            gear=GEAR_FORWARD,
            steering_percent=50.0,
            throttle_percent=50.0,
        )
        state = None
        for _ in range(50):
            state = self.model.step(command, 0.1)

        self.assertIsNotNone(state)
        self.assertGreater(state.x, 0.0)
        self.assertGreater(state.y, 0.0)
        self.assertGreater(state.yaw, 0.0)
        self.assertGreater(state.articulation_angle_deg, 0.0)
        self.assertGreater(state.yaw_rate_rad_per_sec, 0.0)

    def test_brake_has_priority_in_virtual_feedback(self):
        command = DriveCommandValues(
            enable=True,
            gear=GEAR_FORWARD,
            throttle_percent=50.0,
            brake_percent=20.0,
        )
        state = self.model.step(command, 0.1)
        frames = self.model.frames(command, state)
        self.assertEqual(
            frames["drive_pedal_feedback"].data,
            bytes.fromhex("00 00 C8 00 00 00 00 00"),
        )

    def test_new_switches_are_echoed_in_virtual_feedback(self):
        command = DriveCommandValues(
            enable=True,
            gear=GEAR_NEUTRAL,
            engine_start_switch=True,
            manual_auto_switch=True,
            power_on_f3_switch=True,
            gear_up_request=True,
        )
        state = self.model.step(command, 0.1)
        frame = self.model.frames(command, state)["drive_switch_feedback"]
        decoded = self.receive_protocol.decode(
            0x18148011, frame.data, True, channel="can4"
        )
        self.assertEqual(decoded["drive_engine_start_switch_feedback"].value, 1.0)
        self.assertEqual(decoded["drive_engine_stop_switch_feedback"].value, 0.0)
        self.assertEqual(decoded["drive_manual_auto_switch_feedback"].value, 1.0)
        self.assertEqual(decoded["drive_power_on_f3_switch_feedback"].value, 1.0)
        self.assertEqual(decoded["drive_gear_up_request_feedback"].value, 1.0)
        self.assertEqual(decoded["drive_gear_down_request_feedback"].value, 0.0)


if __name__ == "__main__":
    unittest.main()
