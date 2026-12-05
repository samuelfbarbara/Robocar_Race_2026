cmake_minimum_required(VERSION 3.8)
project(trekking_config)

find_package(ament_cmake REQUIRED)
install(DIRECTORY config models assets DESTINATION share/${PROJECT_NAME})
ament_package()
