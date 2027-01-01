cmake_minimum_required(VERSION 3.8)
project(motor_pid)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(calamaro_msgs REQUIRED)

add_executable(asi_pid_node src/asi_pid_node.cpp)
target_include_directories(asi_pid_node
  SYSTEM PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)
ament_target_dependencies(asi_pid_node rclcpp geometry_msgs std_msgs sensor_msgs nav_msgs tf2_ros calamaro_msgs)

install(TARGETS
  asi_pid_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
