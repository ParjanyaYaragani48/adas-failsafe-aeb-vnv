cmake_minimum_required(VERSION 3.16)
project(adas_safety_monitor)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(adas_interfaces REQUIRED)

add_library(safety_monitor_lib
  src/safety_monitor_engine.cpp
)
target_include_directories(safety_monitor_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(safety_monitor_lib behaviortree_cpp)

add_executable(adas_safety_monitor_node
  src/adas_safety_monitor_node.cpp
)
target_link_libraries(adas_safety_monitor_node safety_monitor_lib)
ament_target_dependencies(adas_safety_monitor_node
  rclcpp
  ament_index_cpp
  behaviortree_cpp
  nav_msgs
  sensor_msgs
  std_srvs
  adas_interfaces
)

install(TARGETS
  safety_monitor_lib
  adas_safety_monitor_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_safety_monitor test/test_safety_monitor.cpp)
  target_link_libraries(test_safety_monitor safety_monitor_lib)
endif()

ament_package()
