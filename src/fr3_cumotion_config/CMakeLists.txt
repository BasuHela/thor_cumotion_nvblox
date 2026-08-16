cmake_minimum_required(VERSION 3.16)
project(fr3_cumotion_config)

find_package(ament_cmake REQUIRED)
find_package(franka_description REQUIRED)

find_program(XACRO_EXECUTABLE NAMES xacro REQUIRED)
get_filename_component(
  FRANKA_DESCRIPTION_SHARE_DIR
  "${franka_description_DIR}/.."
  ABSOLUTE
)
set(
  FR3_XACRO
  "${FRANKA_DESCRIPTION_SHARE_DIR}/robots/fr3/fr3.urdf.xacro"
)
set(GENERATED_URDF_DIR "${CMAKE_CURRENT_BINARY_DIR}/generated")
set(GENERATED_URDF "${GENERATED_URDF_DIR}/fr3_hand.urdf")
file(MAKE_DIRECTORY "${GENERATED_URDF_DIR}")

execute_process(
  COMMAND
    "${XACRO_EXECUTABLE}"
    "${FR3_XACRO}"
    hand:=true
    ros2_control:=false
    with_sc:=false
  OUTPUT_FILE "${GENERATED_URDF}"
  ERROR_VARIABLE XACRO_ERROR
  RESULT_VARIABLE XACRO_RESULT
)
if(NOT XACRO_RESULT EQUAL 0)
  message(FATAL_ERROR "Failed to generate FR3 URDF: ${XACRO_ERROR}")
endif()

install(
  FILES "${GENERATED_URDF}"
  DESTINATION "share/${PROJECT_NAME}/urdf"
)
install(
  DIRECTORY config launch xrdf
  DESTINATION "share/${PROJECT_NAME}"
  PATTERN "__pycache__" EXCLUDE
)

ament_package()
