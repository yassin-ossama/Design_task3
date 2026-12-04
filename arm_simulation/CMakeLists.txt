cmake_minimum_required(VERSION 3.8)
project(arm_simulation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf config worlds launch rviz
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS
  scripts/trajectory_publisher.py
  scripts/slider_gui.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
