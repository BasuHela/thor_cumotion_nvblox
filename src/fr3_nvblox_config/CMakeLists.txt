cmake_minimum_required(VERSION 3.16)
project(fr3_nvblox_config)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch params
  DESTINATION "share/${PROJECT_NAME}"
  PATTERN "__pycache__" EXCLUDE
)

install(PROGRAMS
  scripts/depth_cam_emulator.py
  scripts/joint_state_sweeper.py
  scripts/verify_nvblox_map.py
  scripts/wait_esdf_grid_stable.py
  DESTINATION "lib/${PROJECT_NAME}"
)

ament_package()
