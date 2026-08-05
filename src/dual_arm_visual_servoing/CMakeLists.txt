cmake_minimum_required(VERSION 3.8)
project(dual_arm_visual_servoing)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(OpenCV REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(dual_arm_interfaces REQUIRED)

add_executable(visual_servoing src/visual_servoing.cpp)
target_include_directories(visual_servoing PRIVATE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(visual_servoing rclcpp std_msgs sensor_msgs geometry_msgs tf2 tf2_ros OpenCV cv_bridge dual_arm_interfaces)

install(TARGETS visual_servoing
  DESTINATION lib/${PROJECT_NAME})

ament_package()
