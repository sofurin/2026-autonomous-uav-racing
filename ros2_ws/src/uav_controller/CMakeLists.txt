cmake_minimum_required(VERSION 3.8)
project(uav_controller)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(px4_ros2_cpp REQUIRED)
find_package(Eigen3 REQUIRED)

# ==============================================================
# INFRASTRUCTURE: IMU Bridge
# PX4 SensorCombined (FRD) → sensor_msgs/Imu (FLU)
# ==============================================================
add_executable(imu_bridge src/imu_bridge.cpp)
target_include_directories(imu_bridge PUBLIC ${EIGEN3_INCLUDE_DIR})
ament_target_dependencies(imu_bridge rclcpp sensor_msgs px4_msgs)
install(TARGETS imu_bridge DESTINATION lib/${PROJECT_NAME})

# ==============================================================
# INFRASTRUCTURE: Odometry Bridge
# OpenVINS /odomimu (ENU) → PX4 vehicle_visual_odometry (NED)
# ==============================================================
add_executable(odom_bridge src/odom_bridge.cpp)
target_include_directories(odom_bridge PUBLIC ${EIGEN3_INCLUDE_DIR})
ament_target_dependencies(odom_bridge rclcpp nav_msgs geometry_msgs std_msgs px4_msgs px4_ros2_cpp)
install(TARGETS odom_bridge DESTINATION lib/${PROJECT_NAME})

# ==============================================================
# CONTROL: Square waypoint flight
# ==============================================================
add_executable(waypoint_flight_node src/waypoint_flight_node.cpp)
target_include_directories(waypoint_flight_node PUBLIC ${EIGEN3_INCLUDE_DIR})
target_include_directories(waypoint_flight_node PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
ament_target_dependencies(waypoint_flight_node rclcpp nav_msgs std_msgs px4_msgs)
install(TARGETS waypoint_flight_node DESTINATION lib/${PROJECT_NAME})

# ==============================================================
# CONTROL: Shared guarded hover / obstacle-alignment mission controller
# ==============================================================
add_library(mission_controller src/mission_controller.cpp)
target_compile_features(mission_controller PUBLIC cxx_std_17)
target_include_directories(mission_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

add_executable(obs_crossing_flight_node src/obs_crossing_flight_node.cpp)
target_compile_features(obs_crossing_flight_node PUBLIC cxx_std_17)
target_link_libraries(obs_crossing_flight_node mission_controller)
ament_target_dependencies(obs_crossing_flight_node
  geometry_msgs px4_msgs rclcpp std_msgs std_srvs
)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS mission_controller
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
)
install(TARGETS obs_crossing_flight_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_offboard_mission_launch
    test/test_offboard_mission_launch.py
  )
  add_executable(test_landing_mode_policy test/test_landing_mode_policy.cpp)
  target_include_directories(test_landing_mode_policy PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
  add_test(NAME landing_mode_policy COMMAND test_landing_mode_policy)
  add_executable(test_vio_prediction_gate test/test_vio_prediction_gate.cpp)
  target_include_directories(test_vio_prediction_gate PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
  add_test(NAME vio_prediction_gate COMMAND test_vio_prediction_gate)
  add_executable(test_vio_sanity_latch test/test_vio_sanity_latch.cpp)
  target_include_directories(test_vio_sanity_latch PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
  add_test(NAME vio_sanity_latch COMMAND test_vio_sanity_latch)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mission_controller test/test_mission_controller.cpp)
  target_link_libraries(test_mission_controller mission_controller)
endif()

# Install launch files
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
