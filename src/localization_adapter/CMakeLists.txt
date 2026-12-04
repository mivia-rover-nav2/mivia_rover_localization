cmake_minimum_required(VERSION 3.8)
project(localization_adapter)

# --------------------
# Compiler options
# --------------------
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# --------------------
# Dependencies
# --------------------
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(dwm1001_msg REQUIRED)

# (Optional) Keep only if used somewhere in the package
find_package(tf2_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# --------------------
# Target: UWB pose adapter node
# --------------------
add_executable(uwb_pose_adapter_node
  src/uwb_pose_adapter_node.cpp
)

target_include_directories(uwb_pose_adapter_node
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(uwb_pose_adapter_node
  rclcpp
  geometry_msgs
  message_filters
  dwm1001_msg
  tf2_msgs
  tf2
  tf2_ros
)

# --------------------
# Install
# --------------------
install(TARGETS uwb_pose_adapter_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

# --------------------
# Testing / linting
# --------------------
if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()