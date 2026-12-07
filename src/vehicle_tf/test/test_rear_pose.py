#!/usr/bin/env python3
"""Verify reference-point conversion through a changing articulation joint."""
import math
from pathlib import Path
import runpy
import unittest
from unittest.mock import Mock, patch
import xml.etree.ElementTree as ET

import numpy as np
import rospy
import tf2_ros
from geometry_msgs.msg import TransformStamped, PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from tf.transformations import quaternion_from_euler, quaternion_matrix
from vehicle_tf.config import load_config
from vehicle_tf.pose_math import pose_matrix, front_pose, fill_pose, offset_covariance

ROOT = Path(__file__).resolve().parents[1]
RearPoseToBase = runpy.run_path(str(ROOT / "scripts/rear_pose_to_base_node"))["RearPoseToBase"]


def matrix(xyz=(0, 0, 0), rpy=(0, 0, 0)):
    result = quaternion_matrix(quaternion_from_euler(*rpy))
    result[:3, 3] = xyz
    return result


def insert(buffer, parent, child, value, stamp=None):
    transform = TransformStamped()
    transform.header.frame_id = parent
    transform.child_frame_id = child
    pose = Odometry().pose.pose
    fill_pose(pose, value)
    transform.transform.translation.x = pose.position.x
    transform.transform.translation.y = pose.position.y
    transform.transform.translation.z = pose.position.z
    transform.transform.rotation = pose.orientation
    if stamp is None:
        buffer.set_transform_static(transform, "test")
    else:
        transform.header.stamp = stamp
        buffer.set_transform(transform, "test")


@patch("rospy.logwarn_throttle")
class RearPoseTest(unittest.TestCase):
    def node(self, angle):
        node = RearPoseToBase.__new__(RearPoseToBase)
        node.base_frame, node.rear_frame, node.world_frame = "base_link", "rear_os_sensor", "map"
        node.vehicle_odom_frame = "vehicle_odom"
        node.use_vehicle_odom = False
        node.strict_child = True
        node.use_covariance = True
        node.timeout = rospy.Duration(0)
        node.buffer = tf2_ros.Buffer(debug=False)
        node.publisher, node.control_publisher, node.broadcaster = Mock(), Mock(), Mock()
        node.initial_publisher = Mock()
        root = ET.fromstring(load_config(str(ROOT / "urdf/rear_lidar.urdf")).robot_description)
        for joint in root.findall("joint"):
            origin = joint.find("origin")
            value = matrix(tuple(map(float, origin.get("xyz").split())),
                           tuple(map(float, origin.get("rpy").split())))
            stamp = None
            if joint.get("type") == "continuous":
                value = value.dot(matrix(rpy=(0, 0, angle)))
                stamp = rospy.Time(10)
            insert(node.buffer, joint.find("parent").get("link"),
                   joint.find("child").get("link"), value, stamp)
        return node

    def raw_pose(self, node, world_from_base):
        base_from_rear = node.lookup_matrix("base_link", "rear_os_sensor", rospy.Time(10))
        message = Odometry()
        message.header.frame_id = "map"
        message.header.stamp = rospy.Time(10)
        message.child_frame_id = "rear_os_sensor"
        fill_pose(message.pose.pose, world_from_base.dot(base_from_rear))
        message.twist.twist.angular.z = 99  # Must not be copied across the joint.
        return message

    def test_front_pose_recovered_for_straight_left_and_right_articulation(self, warning):
        expected = matrix((12, -3, 0.2), (0.01, -0.03, 0.6))
        for angle in (0, 0.4, -0.4):
            node = self.node(angle)
            node.on_odometry(self.raw_pose(node, expected))
            output = node.publisher.publish.call_args.args[0]
            np.testing.assert_allclose(
                pose_matrix(output.pose.pose.position, output.pose.pose.orientation), expected, atol=1e-10)
            self.assertEqual(output.child_frame_id, "base_link")
            self.assertEqual(output.header.stamp, rospy.Time(10))
            self.assertEqual(output.twist.twist.angular.z, 0)
            self.assertEqual(output.twist.covariance[35], 1e6)
            self.assertEqual(node.broadcaster.sendTransform.call_args.args[0].child_frame_id, "base_link")

    def test_vehicle_odom_topology_does_not_reparent_front_or_rear_frame(self, warning):
        node = self.node(0.3)
        node.use_vehicle_odom = True
        odom_from_base = matrix((2, 1, 0), (0, 0, 0.2))
        insert(node.buffer, "vehicle_odom", "base_link", odom_from_base, rospy.Time(10))
        world_from_base = matrix((12, 4, 0), (0, 0, 0.7))
        node.on_odometry(self.raw_pose(node, world_from_base))
        output = node.broadcaster.sendTransform.call_args.args[0]
        self.assertEqual(output.child_frame_id, "vehicle_odom")
        np.testing.assert_allclose(
            pose_matrix(output.transform.translation, output.transform.rotation).dot(odom_from_base),
            world_from_base, atol=1e-10)

    def test_old_joint_angle_is_not_used_for_new_scan(self, warning):
        node = self.node(0.3)
        message = self.raw_pose(node, np.eye(4))
        message.header.stamp = rospy.Time(20)
        node.on_odometry(message)
        node.publisher.publish.assert_not_called()
        node.broadcaster.sendTransform.assert_not_called()

    def test_wrong_sensor_or_missing_stamp_is_rejected(self, warning):
        node = self.node(0)
        message = self.raw_pose(node, np.eye(4))
        message.child_frame_id = "front_os_sensor"
        node.on_odometry(message)
        message.child_frame_id = "rear_os_sensor"
        message.header.stamp = rospy.Time()
        node.on_odometry(message)
        node.publisher.publish.assert_not_called()

    def test_front_initial_pose_is_converted_to_rear_estimator_pose(self, warning):
        node = self.node(-0.3)
        message = PoseWithCovarianceStamped()
        message.header.stamp = rospy.Time(10)
        message.header.frame_id = "map"
        expected_base = matrix((5, 3, 0), (0, 0, 1))
        fill_pose(message.pose.pose, expected_base)
        node.on_initialpose(message)
        output = node.initial_publisher.publish.call_args.args[0]
        result = pose_matrix(output.pose.pose.position, output.pose.pose.orientation)
        base_from_rear = node.lookup_matrix("base_link", "rear_os_sensor", rospy.Time(10))
        np.testing.assert_allclose(front_pose(result, base_from_rear), expected_base, atol=1e-10)

    def test_lio_mapping_frame_alias_and_legacy_child_label(self, warning):
        node = self.node(0.2)
        node.strict_child = False
        node.use_covariance = False
        insert(node.buffer, "map", "mapping_odom", np.eye(4))
        expected = matrix((8, 4, 0), (0, 0, -0.6))
        message = self.raw_pose(node, expected)
        message.header.frame_id = "mapping_odom"
        message.child_frame_id = "odom_mapping"  # LIO-RF's hardcoded label.
        node.on_odometry(message)
        output = node.publisher.publish.call_args.args[0]
        np.testing.assert_allclose(
            pose_matrix(output.pose.pose.position, output.pose.pose.orientation), expected, atol=1e-10)


class PoseMathTest(unittest.TestCase):
    def test_invalid_pose_is_rejected(self):
        message = Odometry()
        with self.assertRaises(ValueError):
            pose_matrix(message.pose.pose.position, message.pose.pose.orientation)

    def test_covariance_accounts_for_position_change_from_orientation_error(self):
        source = np.eye(6)
        output = np.array(offset_covariance(source.reshape(36), (2, 0, 0))).reshape(6, 6)
        self.assertAlmostEqual(output[1, 1], 5)
        self.assertAlmostEqual(output[2, 2], 5)
        np.testing.assert_allclose(output, output.T)
        self.assertTrue(np.all(np.linalg.eigvalsh(output) >= 0))


if __name__ == "__main__":
    unittest.main()
