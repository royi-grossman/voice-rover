cmake_minimum_required(VERSION 3.22)
project(rover_navigation)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(gyro_bias src/gyro_bias_node.cpp)
target_include_directories(gyro_bias PRIVATE include)
target_link_libraries(gyro_bias rclcpp::rclcpp ${nav_msgs_TARGETS} ${sensor_msgs_TARGETS})

install(TARGETS gyro_bias DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY behavior_trees config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_gyro_bias test/test_gyro_bias.cpp)
  target_include_directories(test_gyro_bias PRIVATE include)
  ament_add_pytest_test(test_nav2_config test/test_nav2_config.py)
endif()

ament_package()
