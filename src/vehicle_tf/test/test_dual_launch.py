"""Parse real launch includes without starting a master or touching sensors."""
from pathlib import Path
import unittest

import roslaunch.config


ROOT = Path(__file__).resolve().parents[1]
DRIVER = ROOT.parent / "ouster-ros/launch/dual_sensor.launch"


def load(path, *args):
    return roslaunch.config.load_config_default([(str(path), list(args))], None)


class DualLaunchTest(unittest.TestCase):
    def test_driver_namespaces_frames_and_ports(self):
        config = load(DRIVER)
        ports = []
        for side, ip, lidar_port, imu_port in (
                ("front", "192.168.1.200", 8500, 8501),
                ("rear", "192.168.1.201", 8502, 8503)):
            ns = "/%s/ouster/" % side
            names = {node.namespace + node.name for node in config.nodes}
            self.assertIn(ns + "os_nodelet_mgr", names)
            self.assertIn(ns + "os_node", names)
            self.assertEqual(config.params[ns + "os_node/sensor_hostname"].value, ip)
            self.assertEqual(config.params[ns + "os_node/lidar_port"].value, lidar_port)
            self.assertEqual(config.params[ns + "os_node/imu_port"].value, imu_port)
            ports.extend((lidar_port, imu_port))
            for param, suffix in (("sensor_frame", "sensor"), ("lidar_frame", "lidar"),
                                  ("imu_frame", "imu"), ("point_cloud_frame", "sensor")):
                self.assertEqual(config.params[ns + "os_cloud_node/" + param].value,
                                 side + "_os_" + suffix)
            self.assertTrue(config.params[ns + "os_cloud_node/pub_static_tf"].value)
        self.assertEqual(len(set(ports)), 4)
        self.assertFalse(any(node.package == "rviz" for node in config.nodes))

    def test_single_sensor_and_network_overrides(self):
        config = load(DRIVER, "front_enabled:=false", "local_ip:=192.168.1.88")
        self.assertFalse(any(node.namespace.startswith("/front/") for node in config.nodes))
        self.assertEqual(config.params["/rear/ouster/os_node/udp_dest"].value, "192.168.1.88")

    def test_vehicle_entry_has_no_can_sender(self):
        config = load(ROOT / "launch/dual_lidar.launch", "viz:=false")
        self.assertFalse(config.params["/use_sim_time"].value)
        names = {node.name for node in config.nodes}
        self.assertIn("articulation_joint_node", names)
        self.assertIn("state_publisher", names)
        self.assertNotIn("vehicle_drive_control_node", names)
        self.assertFalse(any("can_receiver" in name for name in names))

    def test_mapping_reuses_existing_driver_tf_and_can(self):
        config = load(ROOT / "launch/rear_mapping.launch", "start_driver:=false",
                      "start_vehicle_tf:=false", "start_can:=false")
        names = {node.name for node in config.nodes}
        self.assertNotIn("os_node", names)
        self.assertNotIn("state_publisher", names)
        self.assertIn("start_rear_mapping", names)
        self.assertEqual(config.params["/liorf/pointCloudTopic"].value, "/rear/ouster/points")


if __name__ == "__main__":
    unittest.main()
