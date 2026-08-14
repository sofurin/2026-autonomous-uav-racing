cmake_minimum_required(VERSION 3.8)
project(uav_perception)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

# ==============================================================
# PERCEPTION: Square Gate Detector (depth-first)
# ==============================================================
add_executable(square_gate_detector src/square_gate_node.cpp)
target_include_directories(square_gate_detector PUBLIC
  ${EIGEN3_INCLUDE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
ament_target_dependencies(square_gate_detector
  rclcpp sensor_msgs geometry_msgs std_msgs
)
install(TARGETS square_gate_detector DESTINATION lib/${PROJECT_NAME})

# ==============================================================
# SNAPSHOT: Gate Snapshot (one-time point-cloud capture)
# ==============================================================
add_executable(gate_snapshot src/gate_snapshot_node.cpp)
target_include_directories(gate_snapshot PUBLIC
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
ament_target_dependencies(gate_snapshot
  rclcpp sensor_msgs std_msgs
)
install(TARGETS gate_snapshot DESTINATION lib/${PROJECT_NAME})

# Install launch and config
install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

install(FILES README.md DESTINATION share/${PROJECT_NAME})

ament_package()
