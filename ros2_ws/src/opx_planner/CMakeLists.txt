cmake_minimum_required(VERSION 3.8)
project(opx_planner)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(planner_node src/planner_node.cpp)
ament_target_dependencies(planner_node
  rclcpp sensor_msgs nav_msgs geometry_msgs tf2_ros tf2_eigen)
target_link_libraries(planner_node Eigen3::Eigen)
target_compile_features(planner_node PUBLIC cxx_std_17)

install(TARGETS planner_node DESTINATION lib/${PROJECT_NAME})

ament_package()
