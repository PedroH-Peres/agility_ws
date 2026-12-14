cmake_minimum_required(VERSION 3.8)
project(agility_navigation)

find_package(ament_cmake REQUIRED)

install(
    DIRECTORY
        config
        launch
        maps
    DESTINATION share/${PROJECT_NAME}
)

# save_map.py: save the map being built; drive_route.py: drive a fixed
# route in simulation and report the pose error against the ground truth;
# go_to.py: send Nav2 to the named places of config/places.yaml
install(
    PROGRAMS
        scripts/save_map.py
        scripts/drive_route.py
        scripts/go_to.py
    DESTINATION lib/${PROJECT_NAME}
)

ament_package()
