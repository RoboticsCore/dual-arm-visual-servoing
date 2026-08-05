cmake_minimum_required(VERSION 3.8)
project(dual_arm_gui)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTORCC ON)

# AUTOUIC needs to know where the .ui files live so it can generate ui_*.h.
set(CMAKE_AUTOUIC_SEARCH_PATHS ${CMAKE_CURRENT_SOURCE_DIR}/ui)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(dual_arm_interfaces REQUIRED)
find_package(Qt6 REQUIRED COMPONENTS Widgets)

add_executable(robot_control_gui
  src/robot_control_gui.cpp
  include/dual_arm_gui/robot_control_gui.hpp
  ui/robot_control_gui.ui
)

target_include_directories(robot_control_gui PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_BINARY_DIR}>
)

ament_target_dependencies(robot_control_gui
  rclcpp
  rclcpp_action
  std_msgs
  std_srvs
  dual_arm_interfaces
)

target_link_libraries(robot_control_gui Qt6::Widgets)

install(TARGETS robot_control_gui
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
