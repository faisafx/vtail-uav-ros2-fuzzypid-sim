cmake_minimum_required(VERSION 3.8)
project(vtail_fuzzypid_control)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz-msgs10 REQUIRED)

add_executable(vtail_closedloop_node
  src/vtail_closedloop_node.cpp
  src/Pixhawk6C_FuzzyPID_VTail_Embed.c
  src/Pixhawk6C_FuzzyPID_VTail_Embed_data.c
)

target_include_directories(vtail_closedloop_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/vtail_fuzzypid_control>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(vtail_closedloop_node
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  visualization_msgs
  tf2
  tf2_ros
)

add_executable(vtail_gz_sync_node
  src/vtail_gz_sync_node.cpp
)

ament_target_dependencies(vtail_gz_sync_node
  rclcpp
  geometry_msgs
)

target_link_libraries(vtail_gz_sync_node
  gz-transport13::gz-transport13
  gz-msgs10::gz-msgs10
)

install(TARGETS vtail_closedloop_node vtail_gz_sync_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  src/vtail_response_plotter.py
  src/vtail_mavlink_bridge.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
