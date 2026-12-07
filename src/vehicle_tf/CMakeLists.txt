cmake_minimum_required(VERSION 3.0.2)
project(vehicle_tf)
find_package(catkin REQUIRED COMPONENTS rospy sensor_msgs geometry_msgs nav_msgs tf tf2_ros vehicle_can)
catkin_python_setup()
catkin_package(CATKIN_DEPENDS rospy sensor_msgs geometry_msgs nav_msgs tf tf2_ros vehicle_can)
catkin_install_python(PROGRAMS
  scripts/load_rear_urdf
  scripts/articulation_joint_node
  scripts/rear_pose_to_base_node
  scripts/start_rear_mapping
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY launch urdf rviz DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
install(FILES README.md DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
if(CATKIN_ENABLE_TESTING)
  catkin_add_nosetests(test/test_rear_tf.py DEPENDENCIES vehicle_can_generate_messages_py)
  catkin_add_nosetests(test/test_rear_pose.py)
  catkin_add_nosetests(test/test_mapping_setup.py)
  catkin_add_nosetests(test/test_dual_launch.py)
endif()
