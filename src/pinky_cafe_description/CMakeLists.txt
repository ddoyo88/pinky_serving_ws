cmake_minimum_required(VERSION 3.8)
project(pinky_cafe_description)

find_package(ament_cmake REQUIRED)

# Pure data package: URDF/xacro, meshes, parameters, launch and RViz files.
install(
  DIRECTORY config launch meshes rviz urdf
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_xmllint REQUIRED)
  ament_xmllint()
endif()

ament_package()
