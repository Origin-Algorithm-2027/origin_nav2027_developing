cmake_minimum_required(VERSION 3.8)
project(pw_for_livox)

cmake_policy(SET CMP0074 NEW)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake_auto REQUIRED)
find_package(pcl_ros REQUIRED)

ament_auto_find_build_dependencies()
find_package(PCL REQUIRED COMPONENTS common io filters)

ament_auto_add_executable(pw_for_livox_node 
  src/node.cpp
)
target_include_directories(pw_for_livox_node PRIVATE include)
# 5. 手动补充链接 PCL
target_link_libraries(pw_for_livox_node ${PCL_LIBRARIES})

ament_auto_add_executable(pw_for_livox_simu_node 
  src/node_simu.cpp
)
target_include_directories(pw_for_livox_simu_node PRIVATE include)
# 5. 手动补充链接 PCL
target_link_libraries(pw_for_livox_simu_node ${PCL_LIBRARIES})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(TARGETS
  pw_for_livox_node
  pw_for_livox_simu_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()
