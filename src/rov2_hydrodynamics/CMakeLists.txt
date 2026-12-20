cmake_minimum_required(VERSION 3.8)
project(rov2_hydrodynamics)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)

add_executable(hydrodynamics_node src/hydrodynamics_node.cpp)
target_compile_features(hydrodynamics_node PRIVATE cxx_std_17)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(hydrodynamics_node PRIVATE -Wall -Wextra -Wpedantic)
endif()
ament_target_dependencies(hydrodynamics_node rclcpp geometry_msgs nav_msgs tf2)

install(TARGETS hydrodynamics_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()
