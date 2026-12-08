cmake_minimum_required(VERSION 3.8)
project(agility_control)

if(NOT CMAKE_CXX_STANDARD)
    set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

# Swerve kinematics in C++: runs on simulation time without the /clock
# overhead of rclpy (see src/swerve_kinematics.cpp)
add_executable(swerve_kinematics src/swerve_kinematics.cpp)
ament_target_dependencies(swerve_kinematics
    rclcpp geometry_msgs std_msgs sensor_msgs nav_msgs tf2_ros)

install(
    TARGETS swerve_kinematics
    DESTINATION lib/${PROJECT_NAME}
)

install(
    DIRECTORY
        config
        scripts
    DESTINATION share/${PROJECT_NAME}
)

install(
    PROGRAMS
        scripts/agility_teleop.py
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()
