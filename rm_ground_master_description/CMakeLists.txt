cmake_minimum_required(VERSION 3.8)
project(rm_ground_master_description)

find_package(ament_cmake REQUIRED)
install(DIRECTORY urdf config meshes DESTINATION share/${PROJECT_NAME})
ament_package()
