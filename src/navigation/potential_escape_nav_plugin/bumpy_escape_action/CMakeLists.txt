cmake_minimum_required(VERSION 3.8)
project(bumpy_escape_action CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 依赖
find_package(ament_cmake REQUIRED)
find_package(nav2_common REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(nav2_behavior_tree REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav2_core REQUIRED)
find_package(pluginlib REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(rm_interfaces REQUIRED)

nav2_package()

include_directories(
  include
)


# 依赖集合
set(dependencies
  rclcpp
  rclcpp_action
  rclcpp_lifecycle
  nav2_behavior_tree
  nav2_util
  nav2_msgs
  nav_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  geometry_msgs
  std_msgs
  nav2_core
  pluginlib
  behaviortree_cpp
  rm_interfaces
)

# 库名字：nav2_bumpy_escape_action_bt_node
# 这是 Nav2 官方 BT 插件命名规范
add_library(nav2_bumpy_escape_action_bt_node SHARED
  src/bumpy_escape_action.cpp
)

ament_target_dependencies(nav2_bumpy_escape_action_bt_node
  ${dependencies}
)

# BT 插件必须加这个宏
target_compile_definitions(nav2_bumpy_escape_action_bt_node
  PRIVATE BT_PLUGIN_EXPORT
)

# 安装
install(TARGETS nav2_bumpy_escape_action_bt_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include/
)

install(FILES nav2_tree_nodes.xml DESTINATION share/${PROJECT_NAME})



# 导出
ament_export_include_directories(include)
ament_export_libraries(nav2_bumpy_escape_action_bt_node)
ament_export_dependencies(${dependencies})

ament_package()
