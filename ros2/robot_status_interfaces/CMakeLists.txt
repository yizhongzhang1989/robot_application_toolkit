cmake_minimum_required(VERSION 3.8)
project(robot_status_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/SetStatus.srv" "srv/GetStatus.srv" "srv/ListStatus.srv" "srv/DeleteStatus.srv")
ament_export_dependencies(rosidl_default_runtime)
ament_package()
