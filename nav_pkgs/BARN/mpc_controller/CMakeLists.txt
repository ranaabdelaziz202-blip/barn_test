cmake_minimum_required(VERSION 3.0.2)
project(mpc_controller)

find_package(catkin REQUIRED COMPONENTS
  rospy
  geometry_msgs
  sensor_msgs
  nav_msgs
  tf
)

catkin_package()

catkin_install_python(PROGRAMS scripts/mpc_node.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
