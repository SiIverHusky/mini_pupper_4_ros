cmake_minimum_required(VERSION 3.8)
project(mini_pupper_4_policies)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY policies
  DESTINATION share/${PROJECT_NAME}
)
install(
  FILES LICENSE NOTICE PROVENANCE.md README.md
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_policies test/test_policies.py)
endif()

ament_package()
