cmake_minimum_required(VERSION 3.16)
project(adas_fault_injector)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(adas_interfaces REQUIRED)

add_executable(adas_fault_injector_node src/adas_fault_injector_node.cpp)
ament_target_dependencies(adas_fault_injector_node
  rclcpp
  rcl_interfaces
  sensor_msgs
  std_msgs
  adas_interfaces
)

install(TARGETS adas_fault_injector_node DESTINATION lib/${PROJECT_NAME})
ament_package()
