cmake_minimum_required(VERSION 3.8)
project(rm_aim_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# 依赖
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rm_aim_common REQUIRED)
find_package(serialPro REQUIRED)

# 可执行文件
add_executable(aim_controller_node
  src/main.cpp
  src/controller_node.cpp
)

target_include_directories(aim_controller_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(aim_controller_node
  rclcpp
  rm_aim_common
  serialPro
)

# 安装
install(TARGETS
  aim_controller_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

ament_package()

