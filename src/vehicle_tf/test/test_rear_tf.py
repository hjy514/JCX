#!/usr/bin/env python3
import math
from pathlib import Path
import runpy
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

import rospy
from vehicle_can.msg import VehicleState
from vehicle_tf.config import parse_config


ROOT = Path(__file__).resolve().parents[1]
TEMPLATE = (ROOT / "urdf/rear_lidar.urdf").read_text()
ArticulationJointNode = runpy.run_path(
    str(ROOT / "scripts/articulation_joint_node")
)["ArticulationJointNode"]


def configured_root(sign="-1"):
    root = ET.fromstring(TEMPLATE)
    root.set("calibration_ready", "true")
    root.set("articulation_sign", sign)
    # Synthetic geometry for tests, never real calibration values.
    for name, xyz in (
        ("front_axle_to_articulation", "-1 0 0"),
        ("articulation_to_rear_axle", "-2 0 0"),
        ("rear_axle_to_lidar", "-0.5 0 1"),
    ):
        root.find("joint[@name='%s']/origin" % name).set("xyz", xyz)
    return root


def config_from_root(root):
    return parse_config(ET.tostring(root, encoding="unicode"))


def transform(xyz, rpy):
    x, y, z = xyz
    r, p, yaw = rpy
    cr, sr, cp, sp, cy, sy = (math.cos(r), math.sin(r), math.cos(p),
                             math.sin(p), math.cos(yaw), math.sin(yaw))
    return [
        [cy*cp, cy*sp*sr-sy*cr, cy*sp*cr+sy*sr, x],
        [sy*cp, sy*sp*sr+cy*cr, sy*sp*cr-cy*sr, y],
        [-sp, cp*sr, cp*cr, z],
        [0, 0, 0, 1],
    ]


def multiply(a, b):
    return [[sum(a[i][k]*b[k][j] for k in range(4))
             for j in range(4)] for i in range(4)]


def shipped_chain(angle_deg, include_lidar=True):
    config = parse_config(TEMPLATE)
    root = ET.fromstring(config.robot_description)
    result = transform((0, 0, 0), (0, 0, 0))
    names = ["front_axle_to_articulation", "articulation_joint",
             "articulation_to_rear_axle"]
    if include_lidar:
        names.append("rear_axle_to_lidar")
    for name in names:
        joint = root.find("joint[@name='%s']" % name)
        origin = joint.find("origin")
        xyz = tuple(map(float, origin.get("xyz").split()))
        rpy = tuple(map(float, origin.get("rpy").split()))
        result = multiply(result, transform(xyz, rpy))
        if joint.get("type") == "continuous":
            result = multiply(result, transform(
                (0, 0, 0), (0, 0, config.joint_position(angle_deg))
            ))
    return result


class ConfigTest(unittest.TestCase):
    def test_calibration_reconstructs_supplied_straight_lidar_matrix(self):
        expected = [
            [-0.998314341487, -0.058019785673, -0.001476499815, -5.324036646197],
            [0.057957163193, -0.997938374822, 0.027567504271, 0.068461494923],
            [-0.003072916515, 0.027435461132, 0.999618853692, 1.3],
            [0, 0, 0, 1],
        ]
        actual = shipped_chain(0)
        for row in range(4):
            for col in range(4):
                self.assertAlmostEqual(actual[row][col], expected[row][col], places=10)
        self.assertAlmostEqual(shipped_chain(0, False)[0][3], -3.15)

    def test_negative_can_angle_moves_rear_axle_right(self):
        for angle in (30, -30):
            actual = shipped_chain(angle, False)
            theta = math.radians(-angle)
            self.assertAlmostEqual(actual[0][3], -1.4-1.75*math.cos(theta))
            self.assertAlmostEqual(actual[1][3], -1.75*math.sin(theta))
            self.assertAlmostEqual(actual[2][3], 0)
        self.assertLess(shipped_chain(-30, False)[1][3], 0)
        self.assertGreater(shipped_chain(30, False)[1][3], 0)

    def test_unconfirmed_calibration_cannot_publish_tf(self):
        root = configured_root()
        root.set("calibration_ready", "false")
        with self.assertRaisesRegex(ValueError, "尚未填写"):
            config_from_root(root)

    def test_ready_without_sign_is_rejected(self):
        root = configured_root("UNSET")
        with self.assertRaises(ValueError):
            config_from_root(root)

    def test_standard_urdf_contains_both_sensor_branches_without_world_parent(self):
        config = config_from_root(configured_root())
        root = ET.fromstring(config.robot_description)
        self.assertEqual(root.attrib, {"name": "vehicle_sensor_tf"})
        children = {j.find("child").get("link") for j in root.findall("joint")}
        self.assertEqual(children, {"front_os_sensor", "articulation_front", "articulation_rear",
                                    "rear_axle", "rear_os_sensor"})
        self.assertNotIn("base_link", children)

    def test_front_perception_calibration_is_preserved(self):
        root = ET.fromstring(parse_config(TEMPLATE).robot_description)
        origin = root.find("joint[@name='front_axle_to_front_lidar']/origin")
        self.assertEqual(tuple(map(float, origin.get("xyz").split())),
                         (-0.9114, 0.00049, 1.438))
        for actual, expected in zip(map(float, origin.get("rpy").split()),
                                    (-3.2072, 2.3026, 2.2287)):
            self.assertAlmostEqual(math.degrees(actual), expected)

    def test_joint_sign_offset_and_degrees_to_radians(self):
        root = configured_root("-1")
        root.set("articulation_offset_deg", "2")
        config = config_from_root(root)
        self.assertAlmostEqual(config.joint_position(30), math.radians(-28))
        self.assertAlmostEqual(config.joint_position(-30), math.radians(32))
        positive = config_from_root(configured_root("1"))
        self.assertAlmostEqual(positive.joint_position(30), math.pi / 6)
        with self.assertRaises(ValueError):
            config.joint_position(float("nan"))

    def test_invalid_origins_and_axis_are_rejected(self):
        for value in ("nan 0 0", "0 0", "0 inf 0", "a b c"):
            root = configured_root()
            root.find("joint/origin").set("xyz", value)
            with self.assertRaises(ValueError):
                config_from_root(root)
        root = configured_root()
        root.find("joint[@name='articulation_joint']/axis").set("xyz", "0 0 0")
        with self.assertRaises(ValueError):
            config_from_root(root)

    def test_unexpected_branch_or_connection_is_rejected(self):
        root = configured_root()
        root.find("joint/parent").set("link", "map")
        with self.assertRaises(ValueError):
            config_from_root(root)
        root = configured_root()
        ET.SubElement(root, "link", name="unexpected_sensor")
        with self.assertRaises(ValueError):
            config_from_root(root)


@patch("rospy.logwarn_throttle")
class BridgeTest(unittest.TestCase):
    def setUp(self):
        self.node = ArticulationJointNode.__new__(ArticulationJointNode)
        self.node.config = config_from_root(configured_root())
        self.node.timeout = 0.5
        self.node.future_tolerance = 0.1
        self.node.publisher = Mock()

    def message(self):
        message = VehicleState()
        message.header.stamp = rospy.Time.from_sec(99.9)
        message.articulation_angle_valid = True
        message.articulation_angle_deg = 30
        return message

    @patch("rospy.Time.now", return_value=rospy.Time(100))
    def test_publishes_joint_with_original_timestamp(self, now, warning):
        message = self.message()
        self.node.on_state(message)
        result = self.node.publisher.publish.call_args.args[0]
        self.assertEqual(result.header.stamp, message.header.stamp)
        self.assertEqual(result.name, ["articulation_joint"])
        self.assertAlmostEqual(result.position[0], -math.pi / 6)

    @patch("rospy.Time.now", return_value=rospy.Time(100))
    def test_invalid_stale_future_and_nonfinite_states_not_published(self, now, warning):
        for kind in ("invalid", "zero_stamp", "stale", "future", "nan"):
            message = self.message()
            if kind == "invalid":
                message.articulation_angle_valid = False
            elif kind == "zero_stamp":
                message.header.stamp = rospy.Time()
            elif kind == "stale":
                message.header.stamp = rospy.Time(99)
            elif kind == "future":
                message.header.stamp = rospy.Time(101)
            else:
                message.articulation_angle_deg = float("nan")
            self.node.on_state(message)
        self.node.publisher.publish.assert_not_called()


if __name__ == "__main__":
    unittest.main()
