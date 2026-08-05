cmake_minimum_required(VERSION 3.8)
project(dual_arm_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)

# Add new .msg / .srv / .action files to the lists below.
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ArmPose.msg"
  "srv/DifferentialIK.srv"
  "action/Motion.action"
  "action/Trajectory.action"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
