cmake_minimum_required(VERSION 3.8)
project(mini_pupper_4_description)

find_package(ament_cmake REQUIRED)

ament_environment_hooks("env-hooks/mini_pupper_4_description.dsv.in")

install(
  DIRECTORY config launch meshes rviz urdf
  DESTINATION share/${PROJECT_NAME}
)
install(
  FILES LICENSE NOTICE PROVENANCE.md README.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_description test/test_description.py)
endif()

ament_package()
