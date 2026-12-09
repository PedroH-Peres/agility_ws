cmake_minimum_required(VERSION 3.8)
project(agility_gazebo)

find_package(ament_cmake REQUIRED)

install(
    DIRECTORY
        worlds
        models
        launch
        config
        scripts
        rviz
    DESTINATION share/${PROJECT_NAME}
)

# End-to-end validation: ros2 run agility_gazebo validate_sim.py
install(
    PROGRAMS
        scripts/validate_sim.py
        scripts/ground_truth_tf.py
    DESTINATION lib/${PROJECT_NAME}
)

# Loopback-only DDS when sourcing the workspace (see config/cyclonedds_localhost.xml)
ament_environment_hooks(
    "${CMAKE_CURRENT_SOURCE_DIR}/env-hooks/agility_dds.sh.in"
)

ament_package()