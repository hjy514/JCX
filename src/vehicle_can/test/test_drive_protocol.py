#!/usr/bin/env python3

import os
import unittest

from vehicle_can.drive_protocol import (
    DriveCommandValues,
    DriveProtocol,
    DriveProtocolError,
    GEAR_FORWARD,
    GEAR_NEUTRAL,
)
from vehicle_can.protocol import Protocol


class DriveProtocolTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        config = os.path.join(
            os.path.dirname(__file__), "..", "config", "drive_control.yaml"
        )
        cls.protocol = DriveProtocol.from_file(config)
        receive_config = os.path.join(
            os.path.dirname(__file__), "..", "config", "vehicle.yaml"
        )
        cls.receive_protocol = Protocol.from_file(receive_config)

    def test_current_bus_mapping(self):
        self.assertEqual(self.protocol.channel, "can_back_4")
        self.assertEqual(self.protocol.logical_channel, "can4")

    def test_all_excel_transmit_signals_are_configured(self):
        switch_signals = self.protocol.frames["switch_command"]["signals"]
        expected_switch_bits = {
            "engine_start_switch": 0,
            "engine_stop_switch": 1,
            "neutral_request": 3,
            "manual_auto_switch": 4,
            "front_light_switch": 8,
            "rear_light_switch": 9,
            "high_low_beam_switch": 10,
            "power_on_f3_switch": 16,
            "emergency_stop": 17,
            "parking_brake_request": 18,
            "gear_up_request": 19,
            "gear_down_request": 20,
            "left_turn_light_request": 21,
            "right_turn_light_request": 22,
            "reverse_light_request": 23,
            "horn_request": 24,
            "forward_request": 25,
            "reverse_request": 26,
            "alive_counter": 32,
        }
        self.assertEqual(set(switch_signals), set(expected_switch_bits))
        for name, start_bit in expected_switch_bits.items():
            self.assertEqual(switch_signals[name]["start_bit"], start_bit)

        self.assertEqual(
            set(self.protocol.frames["joystick_command"]["signals"]),
            {"steering_raw", "boom_raw", "bucket_raw", "reserved_raw"},
        )
        self.assertEqual(
            set(self.protocol.frames["pedal_command"]["signals"]),
            {"throttle_raw", "brake_raw", "reserved_1_raw", "reserved_2_raw"},
        )

    def test_neutral_frame_has_all_three_joysticks_at_2500(self):
        frames = self.protocol.encode(
            DriveCommandValues(enable=True, gear=GEAR_NEUTRAL), 0
        )
        self.assertEqual(frames[0].arbitration_id, 0x1E5)
        self.assertFalse(frames[0].is_extended)
        self.assertEqual(frames[0].data, bytes.fromhex("08 00 00 00 00 00 00 00"))
        self.assertEqual(frames[1].arbitration_id, 0x1E6)
        self.assertEqual(
            frames[1].data, bytes.fromhex("C4 09 C4 09 C4 09 00 00")
        )
        self.assertEqual(frames[2].arbitration_id, 0x1E7)
        self.assertEqual(frames[2].data, bytes(8))

    def test_forward_50_percent_throttle_and_30_percent_steering(self):
        frames = self.protocol.encode(
            DriveCommandValues(
                enable=True,
                gear=GEAR_FORWARD,
                steering_percent=30.0,
                throttle_percent=50.0,
            ),
            alive_counter=7,
        )
        self.assertEqual(
            frames[0].data, bytes.fromhex("00 00 00 02 07 00 00 00")
        )
        self.assertEqual(
            frames[1].data, bytes.fromhex("B2 0C C4 09 C4 09 00 00")
        )
        self.assertEqual(
            frames[2].data, bytes.fromhex("F4 01 00 00 00 00 00 00")
        )

    def test_light_and_horn_bits_follow_new_autonomous_control_sheet(self):
        frames = self.protocol.encode(
            DriveCommandValues(
                enable=True,
                gear=GEAR_NEUTRAL,
                front_light_switch=True,
                rear_light_switch=True,
                high_low_beam_switch=True,
                left_turn_light_request=True,
                right_turn_light_request=True,
                reverse_light_request=True,
                horn_request=True,
            ),
            alive_counter=0x5A,
        )
        self.assertEqual(
            frames[0].data, bytes.fromhex("08 07 E0 01 5A 00 00 00")
        )

    def test_front_light_only_keeps_neutral_motion_request(self):
        frames = self.protocol.encode(
            DriveCommandValues(
                enable=True,
                gear=GEAR_NEUTRAL,
                front_light_switch=True,
            ),
            alive_counter=1,
        )
        self.assertEqual(
            frames[0].data, bytes.fromhex("08 01 00 00 01 00 00 00")
        )
        self.assertEqual(
            frames[1].data, bytes.fromhex("C4 09 C4 09 C4 09 00 00")
        )
        self.assertEqual(frames[2].data, bytes(8))

    def test_new_remote_state1_switch_bits(self):
        cases = (
            ("engine_start_switch", 0),
            ("engine_stop_switch", 1),
            ("manual_auto_switch", 4),
            ("power_on_f3_switch", 16),
            ("gear_up_request", 19),
            ("gear_down_request", 20),
        )
        for field, bit in cases:
            command = DriveCommandValues(
                enable=True,
                gear=GEAR_NEUTRAL,
                **{field: True}
            )
            frame = self.protocol.encode(command, alive_counter=0)[0]
            self.assertEqual(
                int.from_bytes(frame.data, "little"),
                (1 << 3) | (1 << bit),
                field,
            )

    def test_conflicting_switch_requests_are_rejected(self):
        with self.assertRaises(DriveProtocolError):
            self.protocol.encode(
                DriveCommandValues(
                    enable=True,
                    engine_start_switch=True,
                    engine_stop_switch=True,
                ),
                0,
            )
        with self.assertRaises(DriveProtocolError):
            self.protocol.encode(
                DriveCommandValues(
                    enable=True,
                    gear_up_request=True,
                    gear_down_request=True,
                ),
                0,
            )

    def test_brake_has_priority_over_throttle(self):
        frames = self.protocol.encode(
            DriveCommandValues(
                enable=True,
                gear=GEAR_FORWARD,
                throttle_percent=50.0,
                brake_percent=20.0,
            ),
            alive_counter=0,
        )
        self.assertEqual(
            frames[2].data, bytes.fromhex("00 00 C8 00 00 00 00 00")
        )

    def test_disabled_command_uses_configured_failsafe(self):
        frames = self.protocol.encode(
            DriveCommandValues(
                enable=False,
                gear=GEAR_FORWARD,
                steering_percent=50.0,
                throttle_percent=80.0,
            ),
            alive_counter=12,
        )
        self.assertEqual(
            frames[0].data, bytes.fromhex("08 00 00 00 0C 00 00 00")
        )
        self.assertEqual(
            frames[1].data, bytes.fromhex("C4 09 C4 09 C4 09 00 00")
        )
        self.assertEqual(
            frames[2].data, bytes.fromhex("00 00 E8 03 00 00 00 00")
        )

    def test_alive_counter_wraps(self):
        self.assertEqual(self.protocol.next_alive_counter(254), 255)
        self.assertEqual(self.protocol.next_alive_counter(255), 0)

    def test_steering_feedback_deadband(self):
        self.assertEqual(self.protocol.steering_from_raw(2450), 0.0)
        self.assertEqual(self.protocol.steering_from_raw(2500), 0.0)
        self.assertEqual(self.protocol.steering_from_raw(2550), 0.0)
        self.assertAlmostEqual(self.protocol.steering_from_raw(3250), 30.0)
        self.assertAlmostEqual(self.protocol.steering_from_raw(1750), -30.0)

    def test_arm_requires_fresh_enabled_neutral_zero_throttle_command(self):
        self.assertTrue(
            self.protocol.command_is_safe_to_arm(
                DriveCommandValues(enable=True, gear=GEAR_NEUTRAL)
            )
        )
        self.assertFalse(
            self.protocol.command_is_safe_to_arm(
                DriveCommandValues(enable=False, gear=GEAR_NEUTRAL)
            )
        )
        self.assertFalse(
            self.protocol.command_is_safe_to_arm(
                DriveCommandValues(enable=True, gear=GEAR_FORWARD)
            )
        )
        self.assertFalse(
            self.protocol.command_is_safe_to_arm(
                DriveCommandValues(
                    enable=True, gear=GEAR_NEUTRAL, throttle_percent=1.0
                )
            )
        )

    def test_out_of_range_command_is_rejected(self):
        with self.assertRaises(DriveProtocolError):
            self.protocol.encode(
                DriveCommandValues(enable=True, throttle_percent=100.1), 0
            )
        with self.assertRaises(DriveProtocolError):
            self.protocol.encode(
                DriveCommandValues(enable=True, steering_percent=-101.0), 0
            )

    def test_drive_feedback_frames_are_decoded_on_control_channel(self):
        switch_bits = (0, 4, 8, 16, 18, 19, 21, 24, 25)
        switch_payload = sum(1 << bit for bit in switch_bits).to_bytes(
            8, "little"
        )
        switches = self.receive_protocol.decode(
            0x18148011, switch_payload, True, channel="can4"
        )
        self.assertEqual(
            switches["drive_forward_request_feedback"].value, 1.0
        )
        self.assertEqual(
            switches["drive_parking_brake_request_feedback"].value, 1.0
        )
        self.assertEqual(
            switches["drive_engine_start_switch_feedback"].value, 1.0
        )
        self.assertEqual(
            switches["drive_engine_stop_switch_feedback"].value, 0.0
        )
        self.assertEqual(
            switches["drive_manual_auto_switch_feedback"].value, 1.0
        )
        self.assertEqual(
            switches["drive_front_light_switch_feedback"].value, 1.0
        )
        self.assertEqual(
            switches["drive_power_on_f3_switch_feedback"].value, 1.0
        )
        self.assertEqual(
            switches["drive_gear_up_request_feedback"].value, 1.0
        )
        self.assertEqual(
            switches["drive_left_turn_light_request_feedback"].value, 1.0
        )
        self.assertEqual(
            switches["drive_horn_request_feedback"].value, 1.0
        )
        self.assertEqual(
            switches["drive_reverse_request_feedback"].value, 0.0
        )

        joystick_payload = bytes.fromhex("B2 0C C4 09 C4 09 00 00")
        joystick = self.receive_protocol.decode(
            0x18158011, joystick_payload, True, channel="can4"
        )
        self.assertEqual(
            joystick["drive_steering_raw_feedback"].value, 3250.0
        )
        self.assertEqual(joystick["drive_boom_raw_feedback"].value, 2500.0)
        self.assertEqual(
            joystick["drive_bucket_raw_feedback"].value, 2500.0
        )

        pedal_payload = bytes.fromhex("F4 01 C8 00 00 00 00 00")
        pedals = self.receive_protocol.decode(
            0x18168011, pedal_payload, True, channel="can4"
        )
        self.assertEqual(pedals["drive_throttle_feedback"].value, 50.0)
        self.assertEqual(pedals["drive_brake_feedback"].value, 20.0)


if __name__ == "__main__":
    unittest.main()
