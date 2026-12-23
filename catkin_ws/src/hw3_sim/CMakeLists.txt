cmake_minimum_required(VERSION 3.0.2)
project(hw3_sim)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  gazebo_ros
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/auto_driver.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
