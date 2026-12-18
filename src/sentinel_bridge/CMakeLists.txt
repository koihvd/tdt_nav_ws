cmake_minimum_required(VERSION 3.16)
project(sentinel_bridge CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(sentinel_interfaces REQUIRED)

add_executable(chassis_bridge src/chassis_bridge.cpp)
target_include_directories(chassis_bridge PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(chassis_bridge
  rclcpp geometry_msgs std_srvs sentinel_interfaces)

add_executable(gimbal_tf_adapter src/gimbal_tf_adapter.cpp)
ament_target_dependencies(gimbal_tf_adapter
  rclcpp geometry_msgs nav_msgs tf2 tf2_ros sentinel_interfaces)

add_executable(keyboard_teleop src/keyboard_teleop.cpp)
ament_target_dependencies(keyboard_teleop rclcpp geometry_msgs)

install(TARGETS chassis_bridge gimbal_tf_adapter keyboard_teleop
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
