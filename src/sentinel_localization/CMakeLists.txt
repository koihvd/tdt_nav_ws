cmake_minimum_required(VERSION 3.16)
project(sentinel_localization CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sentinel_interfaces REQUIRED)

set(deps
  rclcpp
  tf2
  tf2_ros
  sensor_msgs
  nav_msgs
  geometry_msgs
  sentinel_interfaces
)

add_executable(loc_guard src/loc_guard.cpp)
target_include_directories(loc_guard PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(loc_guard ${deps})

add_executable(initial_pose_publisher src/initial_pose_publisher.cpp)
ament_target_dependencies(initial_pose_publisher rclcpp geometry_msgs)

install(TARGETS loc_guard initial_pose_publisher
  DESTINATION lib/${PROJECT_NAME}
)

# 工具脚本（不含扩展名，方便 ros2 run 直接调用）
install(PROGRAMS scripts/goal_gui.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME goal_gui
)
install(PROGRAMS scripts/locate.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME locate
)
install(PROGRAMS scripts/activate_nav.sh
  DESTINATION lib/${PROJECT_NAME}
  RENAME activate_nav
)

install(DIRECTORY launch config rviz behavior_trees
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
