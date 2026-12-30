cmake_minimum_required(VERSION 3.22)
project(rebot_arm_rs_sim)

find_package(ament_cmake REQUIRED)

set(ROBOPLAN_URDF "${CMAKE_CURRENT_SOURCE_DIR}/../rebot_arm_rs_roboplan/urdf/rebot_arm_rs.urdf.xacro")
set(UPSTREAM_DESC_DIR "${CMAKE_CURRENT_SOURCE_DIR}/../../external_packages/rebot_arm_rs_ros2/rebot_arm_rs_description")
set(UPSTREAM_MESHES_DIR "${UPSTREAM_DESC_DIR}/meshes")

if(NOT EXISTS "${ROBOPLAN_URDF}")
  message(FATAL_ERROR "Missing URDF xacro at ${ROBOPLAN_URDF}.")
endif()
if(NOT EXISTS "${UPSTREAM_MESHES_DIR}")
  message(FATAL_ERROR
    "Missing robot meshes at ${UPSTREAM_MESHES_DIR}. "
    "Run 'git submodule update --init external_packages/rebot_arm_rs_ros2'.")
endif()

set(EXPANDED_URDF "${CMAKE_CURRENT_BINARY_DIR}/rebot_arm_rs.urdf")
set(SCENE_XML "${CMAKE_CURRENT_BINARY_DIR}/mujoco/scene.xml")
file(MAKE_DIRECTORY "${CMAKE_CURRENT_BINARY_DIR}/mujoco")

add_custom_command(
  OUTPUT "${EXPANDED_URDF}" "${SCENE_XML}"
  COMMAND xacro "${ROBOPLAN_URDF}" hardware_interface:=mock -o "${EXPANDED_URDF}"
  COMMAND python3 "${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_mjcf.py"
    --urdf "${EXPANDED_URDF}"
    --output "${SCENE_XML}"
    --mesh-dir "${UPSTREAM_MESHES_DIR}"
  DEPENDS
    "${ROBOPLAN_URDF}"
    "${CMAKE_CURRENT_SOURCE_DIR}/scripts/generate_mjcf.py"
  COMMENT "Generating MuJoCo 4 MJCF scene.xml from rebot_arm_rs.urdf.xacro"
  VERBATIM
)

add_custom_target(${PROJECT_NAME}_model ALL DEPENDS "${SCENE_XML}" "${EXPANDED_URDF}")

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
install(FILES "${SCENE_XML}" DESTINATION share/${PROJECT_NAME}/mujoco)
install(DIRECTORY "${UPSTREAM_DESC_DIR}/LICENSES" DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/reset_sim.py DESTINATION lib/${PROJECT_NAME} RENAME reset_sim)
install(PROGRAMS scripts/generate_mjcf.py DESTINATION lib/${PROJECT_NAME} RENAME generate_mjcf)

ament_package()
