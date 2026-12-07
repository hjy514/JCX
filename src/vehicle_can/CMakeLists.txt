cmake_minimum_required(VERSION 3.0.2)
project(vehicle_can)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_generation
  nav_msgs
  rospy
  sensor_msgs
  std_msgs
  std_srvs
  tf
  tf2_ros
)

catkin_python_setup()

add_message_files(
  FILES
  CanFrame.msg
  DriveCommand.msg
  DriveControlFeedback.msg
  DriveControlStatus.msg
  SpeedControlCommand.msg
  SpeedControlStatus.msg
  MotionControlCommand.msg
  MotionControlStatus.msg
  VehicleState.msg
)

generate_messages(
  DEPENDENCIES
  geometry_msgs
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS geometry_msgs message_runtime nav_msgs rospy sensor_msgs
                 std_msgs std_srvs tf tf2_ros
)

catkin_install_python(
  PROGRAMS
  scripts/can_receiver_node
  scripts/sim_speed_publisher
  scripts/vehicle_drive_control_node
  scripts/vehicle_drive_feedback_node
  scripts/vehicle_drive_command_mux_node
  scripts/vehicle_monitor_ui
  scripts/vehicle_motion_controller_node
  scripts/vehicle_odometry_node
  scripts/vehicle_parser_node
  scripts/vehicle_speed_controller_node
  scripts/vehicle_virtual_can_node
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/test_drive_protocol.py)
  catkin_add_nosetests(test/test_motion.py)
  catkin_add_nosetests(test/test_imu_rotation.py)
  catkin_add_nosetests(test/test_monitor_ui.py)
  catkin_add_nosetests(test/test_protocol.py)
  catkin_add_nosetests(test/test_speed_control.py)
  catkin_add_nosetests(test/test_steering_control.py)
  catkin_add_nosetests(test/test_virtual_vehicle.py)
endif()

install(
  DIRECTORY config docs launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
