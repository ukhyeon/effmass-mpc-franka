cmake_minimum_required(VERSION 3.8)
project(c6_gateway)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
# two-context gateway (2026-11-19): participant profiles are set through the Fast DDS factory, rmw id is checked
find_package(rmw REQUIRED)
find_package(fastrtps REQUIRED)
find_package(fastcdr REQUIRED)

add_executable(c6_gateway_node src/gateway_node.cpp)
ament_target_dependencies(c6_gateway_node rclcpp std_msgs sensor_msgs trajectory_msgs rmw)
target_link_libraries(c6_gateway_node fastrtps fastcdr)

install(TARGETS c6_gateway_node DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/traj_sender.py scripts/bag_to_npz_c6.py scripts/dds_rtt.py DESTINATION lib/${PROJECT_NAME})

ament_package()
