cmake_minimum_required(VERSION 3.22)
project(rover_suction)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(gz_sim_vendor REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(gz_plugin_vendor REQUIRED)
find_package(gz-plugin2 REQUIRED COMPONENTS register)

add_library(rover_suction SHARED src/suction_system.cpp)
target_include_directories(rover_suction PRIVATE include)
target_link_libraries(rover_suction gz-sim8::gz-sim8 gz-plugin2::register)

install(TARGETS rover_suction DESTINATION lib)
ament_environment_hooks("env/gz_plugins.dsv.in")

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_cups test/test_cups.cpp)
  target_include_directories(test_cups PRIVATE include)
endif()

ament_package()
