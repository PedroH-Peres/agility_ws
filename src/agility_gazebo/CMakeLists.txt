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
    DESTINATION share/${PROJECT_NAME}
)

ament_package()