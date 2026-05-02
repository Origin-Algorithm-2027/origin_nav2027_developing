cmake_minimum_required(VERSION 3.8)
project(force_recovery_bt)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(nav2_util REQUIRED)

add_library(force_recovery_condition_bt_node SHARED
  src/should_force_recovery.cpp
)

target_include_directories(force_recovery_condition_bt_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(force_recovery_condition_bt_node
  rclcpp
  std_msgs
  nav_msgs
  behaviortree_cpp
  nav2_util
)

target_compile_definitions(force_recovery_condition_bt_node PRIVATE BT_PLUGIN_EXPORT)

install(TARGETS force_recovery_condition_bt_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)
ament_export_libraries(force_recovery_condition_bt_node)
ament_export_dependencies(
  rclcpp
  std_msgs
  nav_msgs
  behaviortree_cpp
  nav2_util
)

ament_package()
