cmake_minimum_required(VERSION 3.22)
project(rover_base)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rclcpp REQUIRED)

add_executable(command_stamper src/command_stamper_node.cpp)
target_link_libraries(command_stamper rclcpp::rclcpp ${geometry_msgs_TARGETS})

install(TARGETS command_stamper DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_config test/test_config.py)
  ament_add_pytest_test(test_command_stamper test/test_command_stamper.py)
endif()

ament_package()
