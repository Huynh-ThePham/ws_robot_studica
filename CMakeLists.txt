cmake_minimum_required(VERSION 3.8)
project(mobile_robot)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch meshes urdf worlds scripts
  DESTINATION share/${PROJECT_NAME}
  USE_SOURCE_PERMISSIONS
)

ament_package()
