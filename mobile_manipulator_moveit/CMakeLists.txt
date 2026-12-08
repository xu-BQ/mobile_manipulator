cmake_minimum_required(VERSION 3.8)
project(mobile_manipulator_moveit)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch srdf
        DESTINATION share/${PROJECT_NAME})

ament_package()
