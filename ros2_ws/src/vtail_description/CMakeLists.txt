cmake_minimum_required(VERSION 3.8)
project(vtail_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY meshes urdf models worlds rviz launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
