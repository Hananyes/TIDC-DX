cmake_minimum_required(VERSION 3.8)
project(arena_ide)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    launch
    models
    worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS

  scripts/motion_controller.py
  scripts/truth_localization.py

  DESTINATION lib/${PROJECT_NAME}

)

install(DIRECTORY rviz DESTINATION share/${PROJECT_NAME})

install(DIRECTORY config maps DESTINATION share/${PROJECT_NAME})

ament_package()
