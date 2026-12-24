cmake_minimum_required(VERSION 3.16)
project(adas_control)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(ackermann_msgs REQUIRED)
find_package(adas_interfaces REQUIRED)

add_library(longitudinal_controller_lib
  src/longitudinal_controller.cpp
)
target_include_directories(longitudinal_controller_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(adas_control_node
  src/adas_control_node.cpp
)
target_link_libraries(adas_control_node longitudinal_controller_lib)
ament_target_dependencies(adas_control_node
  rclcpp
  nav_msgs
  ackermann_msgs
  adas_interfaces
)

install(TARGETS
  longitudinal_controller_lib
  adas_control_node
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY include/
  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_longitudinal_controller
    test/test_longitudinal_controller.cpp
  )
  target_link_libraries(test_longitudinal_controller longitudinal_controller_lib)
endif()

ament_package()
