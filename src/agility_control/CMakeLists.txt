cmake_minimum_required(VERSION 3.8)
project(agility_control)

find_package(ament_cmake REQUIRED)

install(
    DIRECTORY
        config
        scripts
    DESTINATION share/${PROJECT_NAME}
)

install(
    PROGRAMS
        scripts/swerve_kinematics.py
        scripts/agility_teleop.py
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()
