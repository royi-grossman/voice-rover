cmake_minimum_required(VERSION 3.22)
project(rover_fleet_map)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(Boost REQUIRED COMPONENTS serialization)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rover_explore REQUIRED)
find_package(rover_interfaces REQUIRED)
find_package(slam_toolbox REQUIRED)
find_package(std_msgs REQUIRED)
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)

# ROS-free core.
add_library(${PROJECT_NAME}_core STATIC src/match.cpp src/relation.cpp)
target_include_directories(${PROJECT_NAME}_core PUBLIC include)
target_link_libraries(${PROJECT_NAME}_core PUBLIC rover_explore::rover_explore_core
  PRIVATE Eigen3::Eigen)

add_executable(fleet_map src/fleet_map_node.cpp)
target_link_libraries(fleet_map ${PROJECT_NAME}_core ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS}
  ${rover_interfaces_TARGETS} ${std_msgs_TARGETS} rclcpp::rclcpp)

# Karto, the library under slam_toolbox, for its pose graphs. Only that one of its libraries: the
# whole list repeats every library some fifty times and keeps the linker busy for minutes.
set(karto_libraries ${slam_toolbox_LIBRARIES})
list(FILTER karto_libraries INCLUDE REGEX "karto")
list(REMOVE_DUPLICATES karto_libraries)
add_executable(join_graphs src/join_graphs.cpp)
target_include_directories(join_graphs SYSTEM PRIVATE ${slam_toolbox_INCLUDE_DIRS})
target_link_libraries(join_graphs ${PROJECT_NAME}_core ${karto_libraries} Boost::serialization Eigen3::Eigen
  pluginlib::pluginlib rclcpp::rclcpp rclcpp_lifecycle::rclcpp_lifecycle yaml-cpp::yaml-cpp)

install(TARGETS fleet_map join_graphs DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(test_relation test/test_relation.cpp)
  target_link_libraries(test_relation ${PROJECT_NAME}_core)
  ament_add_gtest(test_match test/test_match.cpp)
  target_link_libraries(test_match ${PROJECT_NAME}_core)
  ament_add_pytest_test(test_fleet_map_node test/test_fleet_map_node.py TIMEOUT 120)
endif()

ament_package()
