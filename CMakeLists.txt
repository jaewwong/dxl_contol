cmake_minimum_required(VERSION 3.8)
project(dxl_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cango_msgs REQUIRED)

include_directories(
  include
  ../DynamixelSDK/c++/include
)

# Dynamixel 하드웨어 전용 노드
add_executable(dxl_node src/dxl_node.cpp)

ament_target_dependencies(dxl_node
  rclcpp
  std_msgs
)

target_link_libraries(dxl_node
  /home/jaewoong/go2_ws/src/DynamixelSDK/c++/build/linux64/libdxl_x64_cpp.so
)

# cango_control 입력 처리 노드
add_executable(dxl_controller src/dxl_controller.cpp)

ament_target_dependencies(dxl_controller
  rclcpp
  cango_msgs
)

# 판단 로직 노드
add_executable(control_logic_node src/control_logic_node.cpp)

ament_target_dependencies(control_logic_node
  rclcpp
  std_msgs
  cango_msgs
)

install(TARGETS
  dxl_node
  dxl_controller
  control_logic_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()