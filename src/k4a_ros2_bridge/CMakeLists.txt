cmake_minimum_required(VERSION 3.8)
project(k4a_ros2_bridge)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(OpenCV REQUIRED)

find_library(K4A_LIB k4a REQUIRED)
find_path(K4A_INCLUDE_DIR k4a/k4a.h REQUIRED)

add_executable(k4a_bridge_node src/k4a_bridge_node.cpp)
target_include_directories(k4a_bridge_node PRIVATE ${K4A_INCLUDE_DIR})
ament_target_dependencies(k4a_bridge_node rclcpp sensor_msgs std_msgs OpenCV)
target_link_libraries(k4a_bridge_node ${K4A_LIB})

install(TARGETS k4a_bridge_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
