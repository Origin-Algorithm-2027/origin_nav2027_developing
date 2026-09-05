cmake_minimum_required(VERSION 3.8)
project(small_gicp_localization)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

option(SMALL_GICP_NATIVE_OPTIMIZATION
  "Enable -march=native (faster, but the binary is tied to the build CPU)" OFF)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_auto REQUIRED)
ament_auto_find_build_dependencies()
find_package(Eigen3 REQUIRED)
find_package(OpenMP REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io)
find_package(Qt5 REQUIRED COMPONENTS Core)

ament_auto_add_library(${PROJECT_NAME} SHARED
  DIRECTORY src
)

target_include_directories(${PROJECT_NAME} PRIVATE
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
)
target_link_libraries(${PROJECT_NAME}
  Eigen3::Eigen
  OpenMP::OpenMP_CXX
  Qt5::Core
  ${PCL_LIBRARIES}
)
target_compile_options(${PROJECT_NAME} PRIVATE
  ${PCL_DEFINITIONS}
  $<$<CONFIG:Release>:-O3>
)
if(SMALL_GICP_NATIVE_OPTIMIZATION AND
  (CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang"))
  target_compile_options(${PROJECT_NAME} PRIVATE -march=native)
endif()

rclcpp_components_register_node(${PROJECT_NAME}
  PLUGIN small_gicp_localization::SmallGicpLocalization
  EXECUTABLE ${PROJECT_NAME}_node
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  # small_gicp is embedded upstream code; lint only this package's integration layer.
  set(AMENT_LINT_AUTO_FILE_EXCLUDE "include/small_gicp/*/*.hpp")
  ament_lint_auto_find_test_dependencies()
endif()

ament_auto_package(
  INSTALL_TO_SHARE
  launch
  config
)
