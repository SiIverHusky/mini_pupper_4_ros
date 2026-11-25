cmake_minimum_required(VERSION 3.8)
project(mini_pupper_4_navigation)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch rviz DESTINATION share/${PROJECT_NAME})
install(PROGRAMS
  mini_pupper_4_navigation/map_bounds.py
  mini_pupper_4_navigation/navigate_maze.py
  DESTINATION lib/${PROJECT_NAME}
)
install(FILES LICENSE PROVENANCE.md README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_navigation test/test_navigation.py)
endif()

ament_package()
