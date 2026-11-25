cmake_minimum_required(VERSION 3.8)
project(mini_pupper_4_control)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -ffp-contract=off)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(trajectory_msgs REQUIRED)

add_library(stanford_gait_controller
  src/stanford_gait_controller.cpp
  vendor/stanford_gait.cc
  vendor/stanford_kinematics.cc
)
target_compile_features(stanford_gait_controller PUBLIC cxx_std_17)
target_include_directories(stanford_gait_controller
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  PRIVATE vendor
)
add_executable(stanford_locomotion src/stanford_node.cpp)
target_link_libraries(stanford_locomotion stanford_gait_controller)
ament_target_dependencies(stanford_locomotion geometry_msgs rclcpp trajectory_msgs)

install(TARGETS stanford_locomotion DESTINATION lib/${PROJECT_NAME})
install(TARGETS stanford_gait_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch vendor licenses DESTINATION share/${PROJECT_NAME})
install(FILES LICENSE NOTICE PROVENANCE.md README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_stanford_gait test/test_stanford_gait.cpp)
  target_link_libraries(test_stanford_gait stanford_gait_controller)
endif()

ament_export_include_directories(include)
ament_export_libraries(stanford_gait_controller)
ament_package()
