## @file CMakeLists.txt
# @brief Define build, install and optional regression targets for rars01_state_interfaces.
cmake_minimum_required(VERSION 3.16)
project(rars01_state_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME} "msg/ArmFastState.msg")
ament_export_dependencies(rosidl_default_runtime)
ament_package()
