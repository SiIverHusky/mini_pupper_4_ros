cmake_minimum_required(VERSION 3.8)
project(mini_pupper_4_gazebo)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch meshes urdf worlds
  DESTINATION share/${PROJECT_NAME}
)
install(
  FILES LICENSE PROVENANCE.md README.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_gazebo test/test_gazebo.py)
endif()

ament_package()
