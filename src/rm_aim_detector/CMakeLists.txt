cmake_minimum_required(VERSION 3.8)
project(rm_aim_detector)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(rm_aim_common REQUIRED)
find_package(OpenCV REQUIRED)

# 可执行文件
add_executable(armor_detector_node
  src/main.cpp
  src/detector_node.cpp
)

target_include_directories(armor_detector_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)

ament_target_dependencies(armor_detector_node
  rclcpp
  sensor_msgs
  cv_bridge
  rm_aim_common
)

target_link_libraries(armor_detector_node
  ${OpenCV_LIBS}
)

# 安装
install(TARGETS
  armor_detector_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

ament_package()
