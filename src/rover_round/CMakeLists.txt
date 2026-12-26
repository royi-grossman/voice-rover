cmake_minimum_required(VERSION 3.22)
project(rover_round)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(behaviortree_cpp REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(rover_interfaces REQUIRED)
find_package(std_msgs REQUIRED)

# The tree and its nodes, without ROS.
add_library(${PROJECT_NAME}_tree src/tree.cpp)
target_include_directories(${PROJECT_NAME}_tree PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(${PROJECT_NAME}_tree PUBLIC behaviortree_cpp::behaviortree_cpp)

add_executable(round_node src/round_node.cpp)
target_link_libraries(round_node PRIVATE ${PROJECT_NAME}_tree
  ${nav2_msgs_TARGETS} ${rover_interfaces_TARGETS} ${std_msgs_TARGETS}
  rclcpp::rclcpp rclcpp_action::rclcpp_action)

install(TARGETS round_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch trees DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_tree test/test_tree.cpp)
  target_link_libraries(test_tree ${PROJECT_NAME}_tree)
  target_compile_definitions(test_tree PRIVATE
    TREE_FILE="${CMAKE_CURRENT_SOURCE_DIR}/trees/round.xml")
endif()

ament_package()
