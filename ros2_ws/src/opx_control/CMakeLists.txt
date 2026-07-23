cmake_minimum_required(VERSION 3.8)
project(opx_control)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(mission_node src/mission_node.cpp)
ament_target_dependencies(mission_node
  rclcpp px4_msgs nav_msgs geometry_msgs tf2_ros)
target_link_libraries(mission_node Eigen3::Eigen yaml-cpp)
target_compile_features(mission_node PUBLIC cxx_std_17)

install(TARGETS mission_node DESTINATION lib/${PROJECT_NAME})

ament_package()
