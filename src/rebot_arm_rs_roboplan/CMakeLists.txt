cmake_minimum_required(VERSION 3.22)
project(rebot_arm_rs_roboplan)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/PlanAndExecute.action"
  DEPENDENCIES geometry_msgs
)

install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})
install(PROGRAMS rebot_arm_rs_roboplan/planner_node.py DESTINATION lib/${PROJECT_NAME} RENAME planner_node)
install(PROGRAMS rebot_arm_rs_roboplan/viser_node.py DESTINATION lib/${PROJECT_NAME} RENAME viser_node)

ament_package()