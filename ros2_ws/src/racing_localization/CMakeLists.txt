cmake_minimum_required(VERSION 3.8)
project(racing_localization)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(px4_ros2_cpp REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

add_executable(odom_bridge src/odom_bridge.cpp)
target_include_directories(odom_bridge PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/src
  ${EIGEN3_INCLUDE_DIR}
)
ament_target_dependencies(odom_bridge
  geometry_msgs
  nav_msgs
  px4_msgs
  px4_ros2_cpp
  rclcpp
  std_msgs
)
install(TARGETS odom_bridge DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()

  add_executable(test_vio_prediction_gate test/test_vio_prediction_gate.cpp)
  target_include_directories(test_vio_prediction_gate PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
  )
  add_test(NAME vio_prediction_gate COMMAND test_vio_prediction_gate)

  add_executable(test_vio_sanity_latch test/test_vio_sanity_latch.cpp)
  target_include_directories(test_vio_sanity_latch PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
  )
  add_test(NAME vio_sanity_latch COMMAND test_vio_sanity_latch)

  add_executable(test_vio_covariance_gate test/test_vio_covariance_gate.cpp)
  target_include_directories(test_vio_covariance_gate PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/src
  )
  add_test(NAME vio_covariance_gate COMMAND test_vio_covariance_gate)
endif()

ament_package()
