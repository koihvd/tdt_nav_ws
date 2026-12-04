cmake_minimum_required(VERSION 3.16)
project(tdt_nav CXX)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(osqp REQUIRED)
find_package(OsqpEigen REQUIRED)
find_package(OpenCV QUIET)

add_library(${PROJECT_NAME} SHARED
  src/yastar.cpp
  src/kinodynamicAstar.cpp
  src/minimumSnap.cpp
  src/sfcSquare.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# OsqpEigen::OsqpEigen 会把 Eigen 和 osqp 的 include 一起带进来
target_link_libraries(${PROJECT_NAME} PUBLIC
  Eigen3::Eigen
  OsqpEigen::OsqpEigen
)

# OpenCV 是可选的: 只在 getSDF 的快速路径和 cv::Mat 重载里用到。
# 不装 OpenCV 也能编, 但需要 C++20 (yastar.cpp 里那套 Felzenszwalb 用了 std::span)。
if(OpenCV_FOUND)
  target_include_directories(${PROJECT_NAME} PUBLIC ${OpenCV_INCLUDE_DIRS})
  target_link_libraries(${PROJECT_NAME} PUBLIC ${OpenCV_LIBS})
  message(STATUS "tdt_nav: 找到 OpenCV ${OpenCV_VERSION}, 启用快速 SDF 与 cv::Mat 接口")
else()
  message(WARNING "tdt_nav: 未找到 OpenCV, 将走纯 C++ 的 SDF 实现, 需要 C++20")
endif()

install(DIRECTORY include/ DESTINATION include)

install(TARGETS ${PROJECT_NAME}
  EXPORT tdt_navTargets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(EXPORT tdt_navTargets
  NAMESPACE tdt_nav::
  DESTINATION share/tdt_nav/cmake
)

ament_export_targets(tdt_navTargets HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 osqp OsqpEigen)
ament_package()
