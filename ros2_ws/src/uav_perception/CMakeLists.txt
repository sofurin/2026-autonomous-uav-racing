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

# Depth-image obstacle detector. The algorithm projects only sampled depth
# pixels internally; it does not subscribe to or publish ROS PointCloud2.
add_executable(obs_detector src/obs_detector_node.cpp)
target_include_directories(obs_detector PUBLIC
  ${EIGEN3_INCLUDE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
ament_target_dependencies(obs_detector
  rclcpp sensor_msgs geometry_msgs std_msgs
)
install(TARGETS obs_detector DESTINATION lib/${PROJECT_NAME})

# Install launch and config
install(DIRECTORY
  config
  launch
  DESTINATION share/${PROJECT_NAME}
)

install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_obs_detector test/test_obs_detector.cpp)
  target_include_directories(test_obs_detector PRIVATE
    ${EIGEN3_INCLUDE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
endif()

ament_package()
