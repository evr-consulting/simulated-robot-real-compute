cmake_minimum_required(VERSION 3.8)
project(evr_safety)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(rcl_interfaces REQUIRED)

# The decision logic: plain C++17, no ROS. This is what the unit tests exercise.
add_library(evr_safety_core STATIC src/gate_core.cpp)
target_include_directories(evr_safety_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

# The ROS 2 node around it.
add_executable(safety_gate src/safety_gate_node.cpp)
target_link_libraries(safety_gate evr_safety_core)
ament_target_dependencies(safety_gate
  rclcpp geometry_msgs nav_msgs sensor_msgs tf2_msgs tf2_ros diagnostic_msgs std_srvs rcl_interfaces)

install(TARGETS safety_gate DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_gate_core test/test_gate_core.cpp)
  target_link_libraries(test_gate_core evr_safety_core)
  ament_add_gtest(test_auto_ack test/test_auto_ack.cpp)
  target_link_libraries(test_auto_ack evr_safety_core)
endif()

ament_package()
