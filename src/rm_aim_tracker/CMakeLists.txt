cmake_minimum_required(VERSION 3.8)
project(rm_aim_tracker)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rm_aim_common REQUIRED)
find_package(Eigen3 REQUIRED)

# 可执行文件
add_executable(armor_tracker_node
  src/main.cpp
  src/tracker_node.cpp
  src/kalman_filter.cpp
)

target_include_directories(armor_tracker_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${EIGEN3_INCLUDE_DIRS}
)

ament_target_dependencies(armor_tracker_node
  rclcpp
  rm_aim_common
)

# 安装
install(TARGETS
  armor_tracker_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

ament_package()
