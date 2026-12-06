cmake_minimum_required(VERSION 3.8)
project(wlr01_description)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf meshes config launch rviz
  DESTINATION share/${PROJECT_NAME})

install(PROGRAMS tools/check_model.py
  DESTINATION lib/${PROJECT_NAME})

ament_package()
