## @file CMakeLists.txt
# @brief Define build, install and optional regression targets for go2_scene_interfaces.
cmake_minimum_required(VERSION 3.16)
project(go2_scene_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME} "msg/SceneLegSample.msg" "msg/SceneLegBatch.msg")
ament_export_dependencies(rosidl_default_runtime)
ament_package()
