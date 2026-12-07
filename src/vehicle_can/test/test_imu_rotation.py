#!/usr/bin/env python3
"""Check gyro frame direction, uncertainty, and odometry TF handling."""

import math
import os
import runpy
import threading
import unittest
from unittest.mock import Mock, patch

import rospy
import tf2_ros
from geometry_msgs.msg import Quaternion, TransformStamped
from sensor_msgs.msg import Imu
from tf.transformations import quaternion_from_euler

from vehicle_can.imu_rotation import rotate_angular_velocity
from vehicle_can.motion import PlanarIntegrator


VehicleOdometryNode = runpy.run_path(os.path.join(
    os.path.dirname(__file__), "..", "scripts", "vehicle_odometry_node"
))["VehicleOdometryNode"]


class ImuRotationTest(unittest.TestCase):
    def test_rotates_axes_and_anisotropic_covariance_without_mutating_input(self):
        message = Imu()
        message.angular_velocity.x = 1.0
        message.angular_velocity_covariance = [1, 0, 0, 0, 2, 0, 0, 0, 3]
        rotation = Quaternion(*quaternion_from_euler(0, 0, math.pi / 2))
        result = rotate_angular_velocity(message, rotation)
        self.assertAlmostEqual(result.angular_velocity.x, 0)
        self.assertAlmostEqual(result.angular_velocity.y, 1)
        self.assertAlmostEqual(result.angular_velocity.z, 0)
        for actual, expected in zip(result.angular_velocity_covariance,
                                    [2, 0, 0, 0, 1, 0, 0, 0, 3]):
            self.assertAlmostEqual(actual, expected)
        self.assertEqual(message.angular_velocity.x, 1)
        self.assertEqual(message.angular_velocity.y, 0)

    def test_measured_mounting_rotation_recovers_body_yaw_rate(self):
        # A unit base-frame yaw rate, expressed in the tilted sensor axes.
        r, p, y = map(math.radians, (-3.2072, 2.3026, 2.2287))
        message = Imu()
        message.angular_velocity.x = -math.sin(p)
        message.angular_velocity.y = math.cos(p) * math.sin(r)
        message.angular_velocity.z = math.cos(p) * math.cos(r)
        result = rotate_angular_velocity(
            message, Quaternion(*quaternion_from_euler(r, p, y))
        )
        self.assertAlmostEqual(result.angular_velocity.x, 0)
        self.assertAlmostEqual(result.angular_velocity.y, 0)
        self.assertAlmostEqual(result.angular_velocity.z, 1)

    def test_unavailable_covariance_and_invalid_rotation(self):
        message = Imu()
        message.angular_velocity_covariance[0] = -1
        result = rotate_angular_velocity(message, Quaternion(0, 0, 0, 1))
        self.assertEqual(result.angular_velocity_covariance[0], -1)
        with self.assertRaises(ValueError):
            rotate_angular_velocity(message, Quaternion())

    def make_node(self):
        node = VehicleOdometryNode.__new__(VehicleOdometryNode)
        node._base_frame = "base_link"
        node._tf_buffer = Mock()
        node._yaw_rate_axis = "z"
        node._yaw_rate_sign = 1.0
        node._default_yaw_rate_variance = 0.01
        node._lock = threading.Lock()
        node._last_imu_stamp = rospy.Time(1)
        node._speed_at = lambda stamp: (1.0, 0.1, True)
        node._max_dt = 2.0
        node._integrator = PlanarIntegrator()
        node._position_variance = 0.0
        node._yaw_variance = 0.0
        node._invalid_twist_variance = 1000000.0
        node._publish = Mock()
        return node

    def test_odometry_uses_composed_tf_before_selecting_yaw_axis(self):
        node = self.make_node()
        transform = TransformStamped()
        # Source x maps to target z, so picking source z would fail this test.
        transform.transform.rotation = Quaternion(
            *quaternion_from_euler(0, -math.pi / 2, 0)
        )
        node._tf_buffer.lookup_transform.return_value = transform
        message = Imu()
        message.header.frame_id = "os_imu"
        message.header.stamp = rospy.Time(2)
        message.angular_velocity.x = 1
        node._on_imu(message)
        node._tf_buffer.lookup_transform.assert_called_once_with(
            "base_link", "os_imu", rospy.Time(2), rospy.Duration(0)
        )
        self.assertAlmostEqual(node._integrator.pose.yaw, 1)
        self.assertAlmostEqual(node._publish.call_args.args[2], 1)
        self.assertTrue(node._publish.call_args.args[-1])

    def test_already_body_frame_is_not_rotated_twice(self):
        node = self.make_node()
        message = Imu()
        message.header.frame_id = "base_link"
        message.header.stamp = rospy.Time(2)
        message.angular_velocity.z = 0.5
        node._on_imu(message)
        node._tf_buffer.lookup_transform.assert_not_called()
        self.assertAlmostEqual(node._integrator.pose.yaw, 0.5)

    def test_real_tf_buffer_composes_both_mounts_ignoring_translation(self):
        node = self.make_node()
        node._tf_buffer = tf2_ros.Buffer(debug=False)
        for parent, child, angles in (
            ("base_link", "os_sensor", (0, 0, math.pi / 2)),
            ("os_sensor", "os_imu", (0, -math.pi / 2, 0)),
        ):
            transform = TransformStamped()
            transform.header.frame_id = parent
            transform.child_frame_id = child
            transform.transform.rotation = Quaternion(*quaternion_from_euler(*angles))
            transform.transform.translation.x = 100.0
            transform.transform.translation.z = 200.0
            node._tf_buffer.set_transform_static(transform, "test")
        message = Imu()
        message.header.frame_id = "os_imu"
        message.header.stamp = rospy.Time(2)
        message.angular_velocity.x = 1
        message.angular_velocity_covariance[0] = -1
        node._on_imu(message)
        self.assertAlmostEqual(node._integrator.pose.yaw, 1)
        self.assertAlmostEqual(node._publish.call_args.args[2], 1)
        self.assertAlmostEqual(node._publish.call_args.args[4], 0.01)

    @patch("rospy.logwarn_throttle")
    def test_missing_tf_or_frame_does_not_integrate(self, warning):
        node = self.make_node()
        message = Imu()
        message.header.stamp = rospy.Time(2)
        node._on_imu(message)
        node._publish.assert_not_called()
        message.header.frame_id = "os_imu"
        node._tf_buffer.lookup_transform.side_effect = tf2_ros.LookupException("missing")
        node._on_imu(message)
        node._publish.assert_not_called()
        self.assertIsNone(node._last_imu_stamp)
        self.assertEqual(node._integrator.pose.yaw, 0)


if __name__ == "__main__":
    unittest.main()
