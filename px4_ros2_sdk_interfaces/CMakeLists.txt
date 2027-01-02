cmake_minimum_required(VERSION 3.16)
project(px4_ros2_sdk_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
        action/GoTo.action
        action/Land.action
        action/Rtl.action
        action/Takeoff.action
        msg/Reason.msg
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
