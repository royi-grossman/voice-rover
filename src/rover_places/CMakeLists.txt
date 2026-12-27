cmake_minimum_required(VERSION 3.22)
project(rover_places)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(apriltag_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rover_explore REQUIRED)  # occupancy grid header
find_package(rover_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(visualization_msgs REQUIRED)

# ROS-free core.
add_library(${PROJECT_NAME}_core
  src/anchor.cpp src/registry.cpp src/sighting.cpp src/standing.cpp)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>
  ${rover_explore_INCLUDE_DIRS})
target_link_libraries(${PROJECT_NAME}_core rover_explore::rover_explore_core)
set_target_properties(${PROJECT_NAME}_core PROPERTIES POSITION_INDEPENDENT_CODE ON)

add_library(places_component SHARED src/places_node.cpp)
target_link_libraries(places_component PRIVATE ${PROJECT_NAME}_core
  ${apriltag_msgs_TARGETS} ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS}
  ${rover_interfaces_TARGETS} ${std_msgs_TARGETS} ${visualization_msgs_TARGETS} rclcpp::rclcpp rclcpp_components::component
  tf2::tf2 tf2_ros::tf2_ros)
rclcpp_components_register_node(places_component
  PLUGIN "rover_places::PlacesNode" EXECUTABLE places)

install(TARGETS places_component
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_core test/test_core.cpp)
  target_link_libraries(test_core ${PROJECT_NAME}_core)
  ament_add_pytest_test(test_places_node test/test_places_node.py TIMEOUT 120)
  ament_add_pytest_test(test_apriltag_pipeline test/test_apriltag_pipeline.py TIMEOUT 120)
endif()

ament_package()
