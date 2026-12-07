#!/usr/bin/env python3
"""Optional live ROS smoke test on an isolated master; no sensor or CAN nodes."""
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time
from xmlrpc.client import ServerProxy

import numpy as np


def stop(process):
    if process.poll() is None:
        os.killpg(process.pid, signal.SIGINT)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGTERM)
            process.wait(timeout=5)


def main():
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        port = probe.getsockname()[1]
    directory = tempfile.mkdtemp(prefix="vehicle-tf-smoke-")
    os.environ.update(ROS_MASTER_URI="http://127.0.0.1:%s" % port,
                      ROS_IP="127.0.0.1", ROS_HOME=directory,
                      ROS_LOG_DIR=directory + "/logs")
    os.environ.pop("ROS_HOSTNAME", None)
    processes = []

    def launch(command):
        process = subprocess.Popen(command, start_new_session=True,
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        processes.append(process)
        return process

    try:
        launch(["roscore", "-p", str(port)])
        master = ServerProxy(os.environ["ROS_MASTER_URI"])
        deadline = time.monotonic() + 10
        while True:
            try:
                if master.getPid("/vehicle_tf_smoke")[0] == 1:
                    break
            except OSError:
                pass
            if time.monotonic() > deadline:
                raise RuntimeError("Isolated ROS master did not start")
            time.sleep(0.1)

        import rospy
        import tf2_ros
        from nav_msgs.msg import Odometry
        from vehicle_can.msg import VehicleState
        from vehicle_tf.pose_math import pose_matrix, fill_pose
        from tf.transformations import quaternion_matrix, quaternion_from_euler

        rospy.init_node("vehicle_tf_smoke", anonymous=True, disable_signals=True)
        launch(["roslaunch", "vehicle_tf", "vehicle_tf.launch"])
        launch(["roslaunch", "vehicle_tf", "rear_pose_to_base.launch"])
        buffer = tf2_ros.Buffer()
        listener = tf2_ros.TransformListener(buffer)
        state_pub = rospy.Publisher("/vehicle/state", VehicleState, queue_size=10)
        raw_pub = rospy.Publisher("/localization/rear/odom", Odometry, queue_size=10)
        outputs = []
        subscriber = rospy.Subscriber("/odom", Odometry, outputs.append, queue_size=10)
        deadline = time.monotonic() + 15
        while state_pub.get_num_connections() == 0 or raw_pub.get_num_connections() == 0:
            if time.monotonic() > deadline:
                raise RuntimeError("TF/pose nodes did not subscribe; logs: " + directory)
            time.sleep(0.1)
        expected = quaternion_matrix(quaternion_from_euler(0, 0, 0.6))
        expected[:3, 3] = (12, -3, 0.2)
        for angle in (0, 25, -25):
            # Like the real CAN stream, keep publishing while RSP's JointState
            # subscription finishes connecting; a single startup sample may be lost.
            deadline = time.monotonic() + 5
            while True:
                state = VehicleState()
                state.header.stamp = rospy.Time.now()
                state.articulation_angle_valid = True
                state.articulation_angle_deg = angle
                state_pub.publish(state)
                stamp = state.header.stamp
                if buffer.can_transform("base_link", "rear_os_sensor", stamp, rospy.Duration(0.1)):
                    break
                if time.monotonic() > deadline:
                    raise RuntimeError("No articulated TF; logs: " + directory)
            transform = buffer.lookup_transform("base_link", "rear_os_sensor", stamp,
                                                rospy.Duration(3)).transform
            rear_matrix = pose_matrix(transform.translation, transform.rotation)
            raw = Odometry()
            raw.header.stamp = stamp
            raw.header.frame_id = "map"
            raw.child_frame_id = "rear_os_sensor"
            fill_pose(raw.pose.pose, expected.dot(rear_matrix))
            raw_pub.publish(raw)
            deadline = time.monotonic() + 3
            while not any(msg.header.stamp == stamp for msg in outputs):
                if time.monotonic() > deadline:
                    raise RuntimeError("No converted front pose; logs: " + directory)
                time.sleep(0.02)
            result = next(msg for msg in outputs if msg.header.stamp == stamp)
            np.testing.assert_allclose(
                pose_matrix(result.pose.pose.position, result.pose.pose.orientation), expected, atol=1e-9)
            map_base = buffer.lookup_transform("map", "base_link", stamp,
                                               rospy.Duration(3)).transform
            np.testing.assert_allclose(pose_matrix(map_base.translation, map_base.rotation),
                                       expected, atol=1e-9)
            axle = buffer.lookup_transform("base_link", "rear_axle", stamp).transform.translation
            np.testing.assert_allclose((axle.x, axle.y, axle.z),
                                       (-1.4-1.75*math.cos(math.radians(angle)),
                                        -1.75*math.sin(math.radians(angle)), 0), atol=1e-9)
            print("PASS live TF/JointState/pose conversion at articulation %s deg" % angle)
            time.sleep(0.1)
        front = buffer.lookup_transform("base_link", "front_os_sensor", rospy.Time()).transform.translation
        np.testing.assert_allclose((front.x, front.y, front.z), (-0.9114, 0.00049, 1.438))
        print("PASS front perception calibration; isolated ROS logs: " + directory)
        rospy.signal_shutdown("Smoke test complete")
    finally:
        for process in reversed(processes):
            stop(process)


if __name__ == "__main__":
    main()
