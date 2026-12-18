cmake_minimum_required(VERSION 3.22)
project(rebot_arm_rs_moveit NONE)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})

ament_package()
