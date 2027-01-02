cmake_minimum_required(VERSION 3.16)
project(px4_ros2_sdk)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic -Werror -Wno-unused-parameter)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(px4_ros2_cpp REQUIRED)
find_package(px4_ros2_sdk_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)

add_executable(server src/main.cpp)
target_link_libraries(server px4_ros2_cpp::px4_ros2_cpp rclcpp::rclcpp
        rclcpp_action::rclcpp_action ${px4_ros2_sdk_interfaces_TARGETS})
install(TARGETS server DESTINATION lib/${PROJECT_NAME})

ament_python_install_package(${PROJECT_NAME})

add_library(${PROJECT_NAME} INTERFACE)
target_compile_features(${PROJECT_NAME} INTERFACE cxx_std_17)
target_include_directories(${PROJECT_NAME} INTERFACE
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include> $<INSTALL_INTERFACE:include>)
target_link_libraries(${PROJECT_NAME} INTERFACE rclcpp::rclcpp rclcpp_action::rclcpp_action
        ${px4_ros2_sdk_interfaces_TARGETS})
install(DIRECTORY include/ DESTINATION include)
install(TARGETS ${PROJECT_NAME} EXPORT ${PROJECT_NAME})
ament_export_targets(${PROJECT_NAME})
ament_export_dependencies(px4_ros2_sdk_interfaces rclcpp rclcpp_action)

if(BUILD_TESTING)
    find_package(ament_cmake_gtest REQUIRED)
    find_package(ament_cmake_pytest REQUIRED)

    ament_add_gtest(integration_tests test/integration.cpp)
    target_link_libraries(integration_tests px4_ros2_cpp::px4_ros2_cpp rclcpp::rclcpp
            rclcpp_action::rclcpp_action ${px4_ros2_sdk_interfaces_TARGETS})

    ament_add_pytest_test(${PROJECT_NAME}_py_unit_tests test/test_vehicle.py)

    ament_add_gtest(${PROJECT_NAME}_unit_tests test/vehicle.cpp)
    target_link_libraries(${PROJECT_NAME}_unit_tests ${PROJECT_NAME})
endif()

ament_package()
