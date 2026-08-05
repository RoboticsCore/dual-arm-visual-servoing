cmake_minimum_required(VERSION 3.8)
project(dual_arm_controller)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(dual_arm_interfaces REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(ur5_controller src/ur5_controller.cpp)
target_include_directories(ur5_controller PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(ur5_controller
  rclcpp
  rclcpp_action
  dual_arm_interfaces
  moveit_ros_planning_interface
  control_msgs)
target_link_libraries(ur5_controller
  gz-transport::core
  gz-msgs::core)

add_executable(fr3_controller src/fr3_controller.cpp)
target_include_directories(fr3_controller PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(fr3_controller
  rclcpp
  rclcpp_action
  dual_arm_interfaces
  moveit_ros_planning_interface
  controller_manager_msgs
  moveit_msgs
  std_srvs)
  

add_executable(differential_ik src/differential_ik.cpp)
target_include_directories(differential_ik PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
ament_target_dependencies(differential_ik
  rclcpp
  dual_arm_interfaces
  Eigen3)


install(TARGETS
  ur5_controller
  fr3_controller
  differential_ik
  DESTINATION lib/${PROJECT_NAME})

ament_package()
