cmake_minimum_required(VERSION 3.8)
project(ramu_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf worlds config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/auto_dock_node.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
