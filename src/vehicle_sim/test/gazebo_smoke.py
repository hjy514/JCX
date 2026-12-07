#!/usr/bin/env python3
"""Headless end-to-end smoke test on private ROS/Gazebo ports, no hardware."""
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time
from xmlrpc.client import ServerProxy


def free_port():
    with socket.socket() as probe:
        probe.bind(("127.0.0.1", 0))
        return probe.getsockname()[1]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=("sensors", "mapping", "localization"), default="sensors")
    parser.add_argument("--map-file", default="")
    parser.add_argument("--no-drive", action="store_true")
    parser.add_argument("--autonomy", action="store_true")
    args = parser.parse_args()
    directory = Path(tempfile.mkdtemp(prefix="vehicle-gazebo-smoke-"))
    workspace = Path(__file__).resolve().parents[3]
    os.environ.update(ROS_MASTER_URI="http://127.0.0.1:%s" % free_port(),
        GAZEBO_MASTER_URI="http://127.0.0.1:%s" % free_port(), ROS_IP="127.0.0.1",
        ROS_HOME=str(directory), ROS_LOG_DIR=str(directory / "logs"),
        GAZEBO_MODEL_DATABASE_URI="", GAZEBO_PLUGIN_PATH=str(workspace / "devel/lib") + ":" + os.environ.get("GAZEBO_PLUGIN_PATH", ""))
    os.environ.pop("ROS_HOSTNAME", None)
    print("Simulation logs: " + str(directory), flush=True)
    command = ["roslaunch", "vehicle_sim", "full_stack.launch", "gui:=false", "rviz:=false",
               "rings:=16", "columns:=256", "mode:="+args.mode]
    if args.map_file:
        command.append("map_file:="+args.map_file)
    if args.autonomy:
        command.append("enable_autonomy:=true")
    with open(directory / "launcher.log", "w") as log:
        child = subprocess.Popen(command, start_new_session=True, stdout=log, stderr=subprocess.STDOUT)
        try:
            master = ServerProxy(os.environ["ROS_MASTER_URI"])
            deadline = time.monotonic()+30
            while True:
                try:
                    if master.getPid("/gazebo_smoke")[0] == 1:
                        break
                except OSError:
                    pass
                if child.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError("ROS/Gazebo launch failed; inspect " + str(directory / "launcher.log"))
                time.sleep(.2)
            import rospy
            from std_msgs.msg import String
            from nav_msgs.msg import Odometry
            from sensor_msgs.msg import PointCloud2
            from sensor_msgs import point_cloud2
            from std_srvs.srv import SetBool
            from vehicle_can.msg import DriveCommand, VehicleState, MotionControlCommand, MotionControlStatus
            rospy.init_node("gazebo_smoke", anonymous=True, disable_signals=True)
            values = {}
            subscribers = [
                rospy.Subscriber("/simulation/status", String, lambda msg: values.update(status=json.loads(msg.data))),
                rospy.Subscriber("/simulation/ground_truth/base", Odometry, lambda msg: values.update(truth=msg)),
                rospy.Subscriber("/vehicle/state", VehicleState, lambda msg: values.update(vehicle=msg)),
                rospy.Subscriber("/vehicle/motion_control/status", MotionControlStatus, lambda msg: values.update(motion=msg)),
                rospy.Subscriber("/liorf/mapping/map_global", PointCloud2, lambda msg: values.update(map=msg)),
            ]
            deadline = time.monotonic()+100
            while not values.get("status", {}).get("ready"):
                if child.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError("Scene not ready: " + json.dumps(values.get("status", {})))
                time.sleep(.2)
            print("PASS live Gazebo sensors/CAN/TF: " + json.dumps(values["status"]), flush=True)
            def wait_sim(seconds):
                stop_time = rospy.Time.now()+rospy.Duration(seconds)
                limit = time.monotonic()+45
                while rospy.Time.now() < stop_time:
                    if child.poll() is not None or time.monotonic() > limit:
                        raise RuntimeError("Simulation clock stopped during driving")
                    time.sleep(.02)
            if not args.no_drive:
                pub = rospy.Publisher("/vehicle/drive_command", DriveCommand, queue_size=10)
                current = {"command": DriveCommand(enable=True, gear=0, brake_percent=20)}

                def publish(_event):
                    msg = current["command"]
                    msg.header.stamp = rospy.Time.now()
                    pub.publish(msg)
                timer = rospy.Timer(rospy.Duration(.05), publish)

                wait_sim(.6)
                rospy.wait_for_service("/vehicle/drive_control/set_armed", timeout=10)
                response = rospy.ServiceProxy("/vehicle/drive_control/set_armed", SetBool)(True)
                if not response.success:
                    raise RuntimeError("Dry-run arm rejected: " + response.message)
                start_x = values["truth"].pose.pose.position.x
                current["command"] = DriveCommand(enable=True, gear=1, throttle_percent=6)
                wait_sim(2)
                current["command"] = DriveCommand(enable=True, gear=1, throttle_percent=6, steering_percent=30)
                wait_sim(1.5)
                travelled = values["truth"].pose.pose.position.x-start_x
                angle = values["vehicle"].articulation_angle_deg
                if travelled < .1 or angle >= -.5:
                    raise RuntimeError("Plant did not respond through dry-run control: dx=%s angle=%s" % (travelled, angle))
                current["command"] = DriveCommand(enable=True, gear=0, brake_percent=60)
                wait_sim(1)
                print("PASS armed drive/mux/raw-CAN feedback: dx=%.3f m, articulation=%.3f deg" % (travelled, angle), flush=True)
                timer.shutdown()
                motion_pub = rospy.Publisher("/vehicle/motion_control/command", MotionControlCommand, queue_size=10)
                target = {"command": MotionControlCommand(enable=True, gear=0, target_speed_kph=0,
                                                          steering_enable=False)}
                motion_timer = rospy.Timer(rospy.Duration(.05), lambda event: motion_pub.publish(target["command"]))
                rospy.ServiceProxy("/vehicle/drive_command_mux/select_auto", SetBool)(True)
                wait_sim(.6)
                response = rospy.ServiceProxy("/vehicle/drive_control/set_armed", SetBool)(True)
                if not response.success:
                    raise RuntimeError("Re-arm after automatic source switch rejected: " + response.message)
                target["command"] = MotionControlCommand(enable=True, gear=1, target_speed_kph=0,
                                                         steering_enable=True, target_articulation_angle_deg=5)
                wait_sim(3.5)
                angle = values["vehicle"].articulation_angle_deg
                status = values.get("motion")
                if abs(angle-5) > 2 or not status or not status.feedback_valid:
                    raise RuntimeError("Motion closed loop did not track articulation: angle=%s" % angle)
                print("PASS existing motion controller feedback: target=5 deg, actual=%.3f deg" % angle, flush=True)
                target["command"] = MotionControlCommand(enable=True, gear=0, target_speed_kph=0)
                wait_sim(.4)
                motion_timer.shutdown()
            if args.autonomy:
                rospy.wait_for_service("/trajectory_controller_node/set_enabled", timeout=10)
                rospy.ServiceProxy("/vehicle/drive_command_mux/select_auto", SetBool)(True)
                wait_sim(.8)
                response = rospy.ServiceProxy("/vehicle/drive_control/set_armed", SetBool)(True)
                if not response.success:
                    raise RuntimeError("Autonomy neutral standby arm failed: " + response.message)
                start_x = values["truth"].pose.pose.position.x
                rospy.ServiceProxy("/trajectory_controller_node/set_enabled", SetBool)(True)
                wait_sim(5)
                delta = values["truth"].pose.pose.position.x-start_x
                if delta < .1 or not values.get("motion") or not values["motion"].enabled:
                    raise RuntimeError("Trajectory/control adapter did not drive the plant")
                print("PASS trajectory/adapter/motion controller chain: dx=%.3f m" % delta, flush=True)
                rospy.ServiceProxy("/trajectory_controller_node/set_enabled", SetBool)(False)
                wait_sim(.4)
            if args.mode == "mapping":
                deadline = time.monotonic()+30
                while "map" not in values and time.monotonic() < deadline:
                    time.sleep(.2)
                if "map" not in values:
                    raise RuntimeError("LIO did not publish its global point map")
                points = list(point_cloud2.read_points(values["map"], field_names=("x", "y", "z", "intensity"), skip_nans=True))
                output = directory / "GlobalMap.pcd"
                with output.open("w") as stream:
                    stream.write("# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\nCOUNT 1 1 1 1\nWIDTH %s\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS %s\nDATA ascii\n" % (len(points), len(points)))
                    for point in points:
                        stream.write("%.8g %.8g %.8g %.8g\n" % point)
                print("PASS actual LIO map exported: %s (%s points)" % (output, len(points)), flush=True)
            print("FINAL " + json.dumps(values["status"]), flush=True)
            rospy.signal_shutdown("Gazebo smoke complete")
        finally:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
                try:
                    child.wait(timeout=25)
                except subprocess.TimeoutExpired:
                    child.terminate()
                    child.wait(timeout=10)


if __name__ == "__main__":
    main()
