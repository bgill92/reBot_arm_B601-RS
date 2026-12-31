cmake_minimum_required(VERSION 3.22)
project(rebot_arm_rs_roboplan)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "action/PlanAndExecute.action"
  DEPENDENCIES geometry_msgs
)

set(UPSTREAM_DESC_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../external_packages/rebot_arm_rs_ros2/rebot_arm_rs_description")
if(NOT EXISTS "${UPSTREAM_DESC_DIR}/meshes")
  message(FATAL_ERROR
    "Missing robot meshes at ${UPSTREAM_DESC_DIR}/meshes. "
    "Run 'git submodule update --init external_packages/rebot_arm_rs_ros2'.")
endif()

install(DIRECTORY config launch urdf DESTINATION share/${PROJECT_NAME})
install(DIRECTORY "${UPSTREAM_DESC_DIR}/meshes" "${UPSTREAM_DESC_DIR}/LICENSES" DESTINATION share/${PROJECT_NAME})
install(FILES
  rebot_arm_rs_roboplan/orbbec_rgbd.py
  rebot_arm_rs_roboplan/extrinsics_calibration.py
  DESTINATION lib/${PROJECT_NAME}
)
install(PROGRAMS rebot_arm_rs_roboplan/planner_node.py DESTINATION lib/${PROJECT_NAME} RENAME planner_node)
install(PROGRAMS rebot_arm_rs_roboplan/viser_node.py DESTINATION lib/${PROJECT_NAME} RENAME viser_node)
install(PROGRAMS rebot_arm_rs_roboplan/calibrate_camera.py DESTINATION lib/${PROJECT_NAME} RENAME calibrate_camera)

ament_package()
