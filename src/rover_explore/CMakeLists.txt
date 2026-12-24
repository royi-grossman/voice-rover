cmake_minimum_required(VERSION 3.22)
project(rover_explore)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(map_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rover_interfaces REQUIRED)
find_package(tf2_ros REQUIRED)

# ROS-free core.
add_library(${PROJECT_NAME}_core src/frontier.cpp src/coverage.cpp src/planner.cpp)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
set_target_properties(${PROJECT_NAME}_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(explorer_component SHARED src/explorer_node.cpp)
target_link_libraries(explorer_component PRIVATE ${PROJECT_NAME}_core
  ${geometry_msgs_TARGETS} ${map_msgs_TARGETS} ${nav2_msgs_TARGETS} ${nav_msgs_TARGETS}
  ${rover_interfaces_TARGETS} rclcpp::rclcpp rclcpp_action::rclcpp_action
  rclcpp_components::component tf2_ros::tf2_ros)
rclcpp_components_register_node(explorer_component
  PLUGIN "rover_explore::Explorer" EXECUTABLE explorer)

install(TARGETS ${PROJECT_NAME}_core explorer_component EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_core test/test_core.cpp)
  target_link_libraries(test_core ${PROJECT_NAME}_core)
  ament_add_pytest_test(test_explorer_node test/test_explorer_node.py TIMEOUT 120)
endif()

ament_package()
