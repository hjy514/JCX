#!/usr/bin/env python3
import math
from pathlib import Path
import unittest
import contextlib
import io
import runpy
from unittest.mock import patch
import xml.etree.ElementTree as ET
import yaml

import numpy as np
from vehicle_sim.geometry import load_geometry, load_internal_geometry, matrix, front_yaw_rate
from vehicle_sim.model import vehicle_sdf

WORKSPACE = Path(__file__).resolve().parents[3]
URDF = WORKSPACE / "src/vehicle_tf/urdf/rear_lidar.urdf"
METADATA = WORKSPACE / "ouslidar.json"


class SimulationGeometryTest(unittest.TestCase):
    def setUp(self):
        self.geometry = load_geometry(str(URDF))
        self.lidar, self.imu = load_internal_geometry(str(METADATA))

    def test_reuses_calibration_and_internal_metadata(self):
        self.assertAlmostEqual(self.geometry.front_length, 1.4)
        self.assertAlmostEqual(self.geometry.rear_length, 1.75)
        np.testing.assert_allclose(self.geometry.rear_from_front(0)[:3, 3], [-3.15, 0, 0])
        sensor = self.geometry.rear_from_front(0).dot(self.geometry.rear_sensor)
        np.testing.assert_allclose(sensor[:3, 3], [-5.324036646197, .068461494923, 1.3])
        np.testing.assert_allclose(self.lidar[:3, 3], [0, 0, .038195])
        np.testing.assert_allclose(self.imu[:3, 3], [-.002441, -.009725, .007533])

    def test_front_axle_kinematics_has_no_rear_lateral_slip(self):
        for angle in (-.5, 0, .5):
            for angle_rate in (-.1, 0, .1):
                speed, yaw = 2., .4
                omega = front_yaw_rate(speed, angle, angle_rate,
                    self.geometry.front_length, self.geometry.rear_length)
                front_direction = np.array([math.cos(yaw), math.sin(yaw)])
                rear_direction = np.array([math.cos(yaw+angle), math.sin(yaw+angle)])
                left = lambda v: np.array([-v[1], v[0]])
                rear_velocity = speed*front_direction - self.geometry.front_length*omega*left(front_direction) \
                    - self.geometry.rear_length*(omega+angle_rate)*left(rear_direction)
                self.assertAlmostEqual(float(rear_velocity.dot(left(rear_direction))), 0)
        self.assertLess(front_yaw_rate(2, .2, 0, 1.4, 1.75), 0)

    def test_generated_sensor_mount_and_pointcloud_frame_are_consistent(self):
        for part, mount, frame in (("front", self.geometry.front_sensor, "front_os_sensor"),
                                    ("rear", self.geometry.rear_sensor, "rear_os_sensor")):
            root = ET.fromstring(vehicle_sdf(part, self.geometry, self.lidar, 16, 256, 5))
            sensor = root.find("model/link/sensor")
            pose = list(map(float, sensor.findtext("pose").split()))
            np.testing.assert_allclose(matrix(pose[:3], pose[3:]), mount.dot(self.lidar), atol=1e-12)
            self.assertEqual(sensor.findtext("plugin/frameName"), frame)
            self.assertEqual(sensor.findtext("ray/scan/vertical/samples"), "16")
            self.assertEqual(sensor.findtext("ray/scan/horizontal/samples"), "256")
            self.assertEqual(sensor.find("plugin").get("filename"), "libvehicle_sim_ouster.so")

    def test_invalid_sensor_settings_are_rejected(self):
        with self.assertRaises(ValueError):
            vehicle_sdf("rear", self.geometry, self.lidar, 0, 256, 5)

    def test_controller_config_paths_and_geometry_are_serializable(self):
        script = WORKSPACE / "src/vehicle_sim/scripts/generate_sim_config"
        for kind, source in (("motion", WORKSPACE / "src/vehicle_can/config/motion_control.yaml"),
                             ("trajectory", WORKSPACE / "src/mine_autonomy/config/trajectory_control.yaml")):
            output = io.StringIO()
            with patch("sys.argv", [str(script), kind, str(source), str(URDF)]), contextlib.redirect_stdout(output):
                runpy.run_path(str(script), run_name="__main__")
            path = output.getvalue()
            self.assertEqual(path, path.strip())  # roslaunch does not strip command output.
            generated = Path(path)
            try:
                config = yaml.safe_load(generated.read_text())
                if kind == "motion":
                    self.assertEqual(config["steering"]["command_sign"], -1)
                else:
                    self.assertEqual(config["vehicle_geometry"]["front_length_m"], 1.4)
                    self.assertEqual(config["vehicle_geometry"]["rear_length_m"], 1.75)
            finally:
                generated.unlink()


if __name__ == "__main__":
    unittest.main()
