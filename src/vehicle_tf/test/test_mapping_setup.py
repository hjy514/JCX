#!/usr/bin/env python3
"""Check that device TF overrides sample IMU calibration before LIO starts."""
from pathlib import Path
import runpy
import unittest
from unittest.mock import Mock, patch

import numpy as np
import tf2_ros
from geometry_msgs.msg import TransformStamped
from tf.transformations import quaternion_from_euler, quaternion_matrix

MODULE = runpy.run_path(str(Path(__file__).resolve().parents[1] / "scripts/start_rear_mapping"))


class MappingSetupTest(unittest.TestCase):
    def test_runtime_device_extrinsics_are_set_before_algorithm_starts(self):
        q = quaternion_from_euler(0.1, -0.2, 0.3)
        transform = TransformStamped()
        (transform.transform.rotation.x, transform.transform.rotation.y,
         transform.transform.rotation.z, transform.transform.rotation.w) = q
        transform.transform.translation.x = -0.002441
        transform.transform.translation.y = -0.009725
        transform.transform.translation.z = 0.007533
        buffer = Mock()
        buffer.lookup_transform.return_value = transform
        parameters = {}
        child = Mock()
        child.poll.return_value = 0

        def start(command, **kwargs):
            rotation = quaternion_matrix(q)[:3, :3]
            np.testing.assert_allclose(parameters["/liorf/extrinsicRot"], rotation.reshape(9))
            np.testing.assert_allclose(parameters["/liorf/extrinsicRPY"], rotation.T.reshape(9))
            self.assertEqual(parameters["/liorf/extrinsicTrans"], [-0.002441, -0.009725, 0.007533])
            self.assertEqual(command, ["roslaunch", "vehicle_tf", "liorf_modules.launch"])
            self.assertTrue(kwargs["start_new_session"])
            return child

        with patch("rospy.init_node"), patch("rospy.loginfo"), patch("rospy.on_shutdown"), \
                patch("rospy.get_param", side_effect=lambda name, default=None: default), \
                patch("rospy.is_shutdown", side_effect=[False, True, True]), \
                patch("rospy.set_param", side_effect=lambda name, value: parameters.update({name: value})), \
                patch("tf2_ros.Buffer", return_value=buffer), \
                patch("tf2_ros.TransformListener"), \
                patch("subprocess.Popen", side_effect=start) as launch:
            MODULE["main"]()
            launch.assert_called_once()

    def test_missing_device_tf_does_not_start_algorithm(self):
        buffer = Mock()
        buffer.lookup_transform.side_effect = tf2_ros.LookupException("missing")
        with patch("rospy.init_node"), \
                patch("rospy.get_param", side_effect=lambda name, default=None: default), \
                patch("rospy.is_shutdown", return_value=False), \
                patch("tf2_ros.Buffer", return_value=buffer), patch("tf2_ros.TransformListener"), \
                patch("time.monotonic", side_effect=[0, 31]), \
                patch("subprocess.Popen") as launch:
            with self.assertRaisesRegex(RuntimeError, "No rear sensor/IMU TF"):
                MODULE["main"]()
            launch.assert_not_called()


if __name__ == "__main__":
    unittest.main()
