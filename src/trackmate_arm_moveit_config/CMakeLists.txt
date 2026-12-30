cmake_minimum_required(VERSION 3.8)
project(trackmate_arm_moveit_config)

find_package(ament_cmake REQUIRED)

# Optional Jetson-only MoveIt 2 config bundle (zero MoveIt CMake build deps).
install(
  DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
