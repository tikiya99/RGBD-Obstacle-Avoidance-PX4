cmake_minimum_required(VERSION 3.8)
project(opx_perception)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(cloud_relay src/cloud_relay.cpp)
ament_target_dependencies(cloud_relay rclcpp sensor_msgs)
target_compile_features(cloud_relay PUBLIC cxx_std_17)

install(TARGETS cloud_relay DESTINATION lib/${PROJECT_NAME})

# SITL-only: native gz-transport -> ROS cloud source (skips ros_gz_bridge for
# the heavy pointcloud; see header comment in the source file).
find_package(gz-transport13 QUIET)
find_package(gz-msgs10 QUIET)
if(gz-transport13_FOUND AND gz-msgs10_FOUND)
  add_executable(gz_cloud_source src/gz_cloud_source.cpp)
  ament_target_dependencies(gz_cloud_source rclcpp sensor_msgs)
  target_link_libraries(gz_cloud_source
    gz-transport13::gz-transport13 gz-msgs10::gz-msgs10)
  target_compile_features(gz_cloud_source PUBLIC cxx_std_17)
  install(TARGETS gz_cloud_source DESTINATION lib/${PROJECT_NAME})
else()
  message(STATUS "gz-transport13/gz-msgs10 not found - skipping gz_cloud_source (fine on the Jetson)")
endif()
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
