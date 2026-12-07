#!/usr/bin/env python3

import importlib.machinery
import importlib.util
import os
from types import SimpleNamespace
import unittest
from unittest import mock


def _load_ui_module():
    path = os.path.join(
        os.path.dirname(__file__), "..", "scripts", "vehicle_monitor_ui"
    )
    loader = importlib.machinery.SourceFileLoader("vehicle_monitor_ui_test", path)
    spec = importlib.util.spec_from_loader(loader.name, loader)
    module = importlib.util.module_from_spec(spec)
    loader.exec_module(module)
    return module


UI = _load_ui_module()


class MonitorFrequencyTest(unittest.TestCase):
    @staticmethod
    def _frame(frame_id=0x180E80D2):
        return SimpleNamespace(
            id=frame_id,
            is_extended=True,
            dlc=8,
            is_error=False,
            is_rtr=False,
        )

    def test_individual_can_id_rate_is_measured(self):
        store = UI.MonitorStore()
        timestamps = [index * 0.1 for index in range(21)] + [2.0]
        with mock.patch.object(UI.time, "monotonic", side_effect=timestamps):
            for _ in range(21):
                store.record_raw("can3", self._frame())
            snapshot = store.frame_rate_snapshot("can3", 0x180E80D2, True)
        self.assertAlmostEqual(snapshot["rate"], 10.0)
        self.assertAlmostEqual(snapshot["age"], 0.0)

    def test_unseen_can_id_has_no_age(self):
        store = UI.MonitorStore()
        snapshot = store.frame_rate_snapshot("can3", 0x180480D2, True)
        self.assertIsNone(snapshot["age"])
        self.assertEqual(snapshot["rate"], 0.0)

    def test_every_displayed_can_value_has_a_source_mapping(self):
        vehicle_fields = {name for name, _, _ in UI.VEHICLE_FIELDS}
        feedback_fields = {name for name, _, _ in UI.FEEDBACK_FIELDS}
        self.assertEqual(vehicle_fields, set(UI.VEHICLE_FIELD_SOURCES))
        self.assertEqual(feedback_fields, set(UI.FEEDBACK_FIELD_SOURCES))

    def test_ui_labels_absolute_and_signed_articulation_angles(self):
        vehicle_labels = {name: label for name, label, _ in UI.VEHICLE_FIELDS}
        self.assertIn("0–360", vehicle_labels["steering_encoder_angle_deg"])
        self.assertIn(
            "左转+ / 右转-", vehicle_labels["articulation_angle_deg"]
        )


class VehicleHealthTest(unittest.TestCase):
    @staticmethod
    def _values(**overrides):
        values = {
            "speed_valid": True,
            "direction_valid": True,
            "manual_remote_mode_valid": True,
            "key_position_valid": True,
            "current_gear_valid": True,
            "parking_brake_valve_valid": True,
            "speed_kph": 0.0,
            "travel_direction": "N",
            "manual_remote_mode": "REMOTE",
            "key_position": "ON",
            "current_gear": "1",
            "parking_brake_valve_active": True,
        }
        values.update(overrides)
        return values

    @staticmethod
    def _frequencies(**ages):
        result = {}
        for valid_name, _, _, _ in UI.VCU_HEALTH_RULES:
            result[valid_name] = {
                "rate": 10.0,
                "age": ages.get(valid_name, 0.01),
                "source": "CAN3 test",
            }
        return result

    def test_all_required_vcu_fields_valid_has_no_issue(self):
        issues = UI._vehicle_health_issues(
            self._values(), self._frequencies()
        )
        self.assertEqual(issues, [])

    def test_missing_speed_frame_is_reported(self):
        values = self._values(speed_valid=False)
        frequencies = self._frequencies(speed_valid=None)
        issues = UI._vehicle_health_issues(values, frequencies)
        self.assertEqual(issues[0]["label"], "车速")
        self.assertIn("未收到", issues[0]["cause"])

    def test_stale_direction_frame_is_reported(self):
        values = self._values(direction_valid=False)
        frequencies = self._frequencies(direction_valid=0.45)
        issues = UI._vehicle_health_issues(values, frequencies)
        self.assertEqual(issues[0]["label"], "行驶方向")
        self.assertIn("超时", issues[0]["cause"])

    def test_invalid_vcu_value_is_reported(self):
        values = self._values(
            manual_remote_mode_valid=False,
            manual_remote_mode="INVALID",
        )
        issues = UI._vehicle_health_issues(values, self._frequencies())
        self.assertEqual(issues[0]["label"], "手动/遥控状态")
        self.assertIn("VCU 返回值为 INVALID", issues[0]["cause"])


if __name__ == "__main__":
    unittest.main()
