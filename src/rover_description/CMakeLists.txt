cmake_minimum_required(VERSION 3.16)
project(rover_description NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf meshes DESTINATION share/${PROJECT_NAME})

ament_package()
