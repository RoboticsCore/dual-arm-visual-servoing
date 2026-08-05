cmake_minimum_required(VERSION 3.8)
project(ur5_description)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)

install(
  DIRECTORY meshes urdf config worlds
  DESTINATION share/${PROJECT_NAME}
)

# Put this package's share/ directory on GZ_SIM_RESOURCE_PATH when the workspace
# is sourced. Without it, Gazebo cannot resolve the package:// mesh URIs (it
# rewrites them to model:// and searches this variable), so the robot spawns and
# simulates but renders as nothing at all.
#
# An environment hook rather than <set_env> in the launch file: Gazebo runs the
# server and the GUI as two separate processes, and the GUI -- the one that
# loads the visual meshes -- does not inherit variables set at launch scope.
# Exporting it at source time reaches both.
ament_environment_hooks("${CMAKE_CURRENT_SOURCE_DIR}/hooks/gz_resource_path.dsv.in")

ament_package()