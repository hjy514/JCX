cmake_minimum_required(VERSION 3.0.2)
project(mine_autonomy)

find_package(catkin REQUIRED COMPONENTS
  geometry_msgs
  message_generation
  nav_msgs
  rospy
  std_msgs
  std_srvs
  vehicle_can
)

catkin_python_setup()

add_message_files(
  FILES
  Trajectory.msg
  TrajectoryControlStatus.msg
  TrajectoryPoint.msg
)

generate_messages(
  DEPENDENCIES
  geometry_msgs
  std_msgs
)

catkin_package(
  CATKIN_DEPENDS geometry_msgs message_runtime nav_msgs rospy std_msgs
                 std_srvs vehicle_can
)

catkin_install_python(
  PROGRAMS
  scripts/route_publisher_node
  scripts/trajectory_controller_node
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/test_route.py)
  catkin_add_nosetests(test/test_trajectory_control.py)
endif()

install(
  DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

