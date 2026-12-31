cmake_minimum_required(VERSION 3.8)
project(ecofleet)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/fleet_manager.py scripts/web_dashboard.py scripts/demo.py DESTINATION lib/${PROJECT_NAME})
install(FILES scripts/optimizer.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch web DESTINATION share/${PROJECT_NAME})

ament_package()
