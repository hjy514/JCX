#!/usr/bin/env python3

import os
import unittest

from vehicle_can.protocol import Protocol
from vehicle_can.motion import signed_speed_mps


class ProtocolTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        config = os.path.join(
            os.path.dirname(__file__), "..", "config", "vehicle.yaml"
        )
        cls.protocol = Protocol.from_file(config)

    def test_vehicle_speed(self):
        payload = bytes([0, 0, 0, 0, 0, 41, 0, 0])
        decoded = self.protocol.decode(
            0x180E80D2, payload, True, channel="can3"
        )
        self.assertAlmostEqual(decoded["vehicle_speed"].value, 41.0)

    def test_steering_and_brake_pressures(self):
        payload = (1234).to_bytes(2, "little")
        payload += (2500).to_bytes(2, "little") + bytes(4)
        decoded = self.protocol.decode(
            0x180480D2, payload, True, channel="can3"
        )
        self.assertAlmostEqual(decoded["brake_pedal_pressure"].value, 123.4)
        self.assertAlmostEqual(decoded["steering_pump_pressure"].value, 250.0)

    def test_mcu_motor_speed_and_torque(self):
        payload = (7500).to_bytes(2, "little")
        payload += (3450).to_bytes(2, "little") + bytes(4)
        decoded = self.protocol.decode(
            0x18FF41F0, payload, True, channel="can4"
        )
        self.assertEqual(decoded["motor_speed"].value, 1500.0)
        self.assertEqual(decoded["motor_torque"].value, 250.0)

    def test_vcu_buttons_and_brake_switch(self):
        raw = (1 << 0) | (1 << 7) | (1 << 9) | (1 << 12) | (1 << 13) | (1 << 27)
        payload = raw.to_bytes(8, "little")
        decoded = self.protocol.decode(
            0x180180D2, payload, True, channel="can3"
        )
        self.assertEqual(decoded["shift_down_button"].value, 1.0)
        self.assertEqual(decoded["parking_brake_valve"].value, 1)
        self.assertEqual(decoded["shift_up_button"].value, 0.0)
        self.assertEqual(decoded["start_button"].value, 1.0)
        self.assertEqual(decoded["horn_button"].value, 1.0)
        self.assertEqual(decoded["parking_brake_button"].value, 1.0)
        self.assertEqual(decoded["brake_switch"].value, 1.0)

        shift_up = self.protocol.decode(
            0x180180D2, (1 << 10).to_bytes(8, "little"), True, channel="can3"
        )
        self.assertEqual(shift_up["shift_down_button"].value, 0.0)
        self.assertEqual(shift_up["shift_up_button"].value, 1.0)

    def test_travel_direction_choices(self):
        for raw, expected in ((0, "N"), (1, "F"), (2, "R"), (3, "INVALID")):
            payload = (raw << 16).to_bytes(8, "little")
            decoded = self.protocol.decode(
                0x180180D2, payload, True, channel="can3"
            )
            self.assertEqual(decoded["travel_direction"].value, expected)

    def test_manual_remote_status_choices(self):
        expected_values = ("INVALID", "MANUAL", "REMOTE", "INVALID")
        for raw, expected in enumerate(expected_values):
            payload = (raw << 20).to_bytes(8, "little")
            decoded = self.protocol.decode(
                0x180180D2, payload, True, channel="can3"
            )
            self.assertEqual(decoded["manual_remote_status"].value, expected)

    def test_key_position_choices(self):
        for raw, expected in enumerate(("INVALID", "ACC", "ON", "START")):
            payload = (raw << 18).to_bytes(8, "little")
            decoded = self.protocol.decode(
                0x180180D2, payload, True, channel="can3"
            )
            self.assertEqual(decoded["key_position"].value, expected)

    def test_vehicle_tilt_uses_excel_one_complement_rule(self):
        payload = bytes.fromhex("94 11 6B EE 00 00 00 00")
        decoded = self.protocol.decode(0x111, payload, False, channel="can4")
        self.assertAlmostEqual(decoded["vehicle_tilt_x"].value, 45.0)
        self.assertAlmostEqual(decoded["vehicle_tilt_y"].value, -45.0)

    def test_steering_encoder_uses_low_twelve_bits(self):
        payload = bytes.fromhex("00 F8 00 00 00 00 00 00")
        decoded = self.protocol.decode(
            0x18163011, payload, True, channel="can4"
        )
        self.assertAlmostEqual(decoded["steering_encoder_angle"].value, 180.0)

    def test_current_gear_choices(self):
        expected_values = ("N", "1", "2", "3", "4", "INVALID", "INVALID", "INVALID")
        for raw, expected in enumerate(expected_values):
            payload = (raw << 40).to_bytes(8, "little")
            decoded = self.protocol.decode(
                0x180180D2, payload, True, channel="can3"
            )
            self.assertEqual(decoded["current_gear"].value, expected)

    def test_signed_speed(self):
        self.assertAlmostEqual(signed_speed_mps(36.0, "F"), 10.0)
        self.assertAlmostEqual(signed_speed_mps(36.0, "R"), -10.0)
        self.assertAlmostEqual(signed_speed_mps(36.0, "N"), 0.0)
        with self.assertRaises(ValueError):
            signed_speed_mps(36.0, "INVALID")

    def test_standard_frame_does_not_match_extended_protocol(self):
        decoded = self.protocol.decode(
            0x180E80D2, bytes(8), False, channel="can3"
        )
        self.assertEqual(decoded, {})

    def test_frame_does_not_cross_can_channels(self):
        self.assertEqual(
            self.protocol.decode(
                0x180180D2, bytes(8), True, channel="can4"
            ),
            {},
        )
        self.assertEqual(
            self.protocol.decode(
                0x18FF41F0, bytes(8), True, channel="can3"
            ),
            {},
        )
        self.assertEqual(
            self.protocol.decode(0x111, bytes(8), False, channel="can3"),
            {},
        )

    def test_same_id_can_have_different_meanings_on_different_buses(self):
        protocol = Protocol(
            {
                "frames": {
                    "bus_zero": {
                        "id": 0x123,
                        "channel": "can0",
                        "signals": {
                            "value_zero": {"start_bit": 0, "length": 8}
                        },
                    },
                    "bus_one": {
                        "id": 0x123,
                        "channel": "can1",
                        "signals": {
                            "value_one": {"start_bit": 0, "length": 8}
                        },
                    },
                }
            }
        )
        self.assertIn(
            "value_zero", protocol.decode(0x123, b"\x07", channel="can0")
        )
        self.assertIn(
            "value_one", protocol.decode(0x123, b"\x07", channel="can1")
        )
        self.assertEqual(protocol.decode(0x123, b"\x07", channel="can2"), {})


if __name__ == "__main__":
    unittest.main()
