cmake_minimum_required(VERSION 3.8)
project(pb2025_livox_direct)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(livox_ros_driver2 REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(livox_custom_to_pointcloud2 src/livox_custom_to_pointcloud2.cpp)
ament_target_dependencies(
  livox_custom_to_pointcloud2
  livox_ros_driver2
  rclcpp
  sensor_msgs
)

install(TARGETS livox_custom_to_pointcloud2 DESTINATION lib/${PROJECT_NAME})

ament_package()
