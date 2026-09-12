cmake_minimum_required(VERSION 3.20)
project(ir_roi_adapter LANGUAGES CXX)

# Standalone offline test build. No ROS, no colcon, no ament:
#   cmake -S . -B /tmp/ir-roi-dsh-build-0911 \
#     -DTEAMMATE_INCLUDE=/home/lenovo/uav/reference_repos/nuc-latest-9fa3535-20260911/src/uav_perception/include \
#     -DRACING_INCLUDE=/home/lenovo/uav/worktrees/ir-proposal-adaptation-20260911/ros2_ws/src/racing_perception_cpp/include
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Upstream headers are consumed in place; nothing is copied into this project.
if(NOT DEFINED TEAMMATE_INCLUDE)
  message(FATAL_ERROR
    "Pass -DTEAMMATE_INCLUDE=<dir containing uav_perception/ir_gate_detector.hpp>")
endif()
if(NOT DEFINED RACING_INCLUDE)
  message(FATAL_ERROR
    "Pass -DRACING_INCLUDE=<dir containing racing_perception_cpp/obs_detector.hpp>")
endif()

find_package(OpenCV 4 REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(Eigen3 REQUIRED)
find_package(GTest REQUIRED)

add_executable(test_ir_roi_adapter test_ir_roi_adapter.cpp)
target_include_directories(test_ir_roi_adapter PRIVATE
  "${CMAKE_CURRENT_SOURCE_DIR}"
  "${TEAMMATE_INCLUDE}"
  "${RACING_INCLUDE}")
target_link_libraries(test_ir_roi_adapter PRIVATE
  ${OpenCV_LIBS}
  Eigen3::Eigen
  GTest::gtest
  GTest::gtest_main)
target_compile_options(test_ir_roi_adapter PRIVATE -Wall -Wextra)

enable_testing()
add_test(NAME ir_roi_adapter COMMAND test_ir_roi_adapter)

add_executable(replay replay.cpp)
target_include_directories(replay PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "${TEAMMATE_INCLUDE}" "${RACING_INCLUDE}")
target_link_libraries(replay PRIVATE ${OpenCV_LIBS} Eigen3::Eigen)
target_compile_options(replay PRIVATE -Wall -Wextra)

add_executable(test_supplemental_geometry test_supplemental_geometry.cpp)
target_include_directories(test_supplemental_geometry PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "${RACING_INCLUDE}")
target_link_libraries(test_supplemental_geometry PRIVATE Eigen3::Eigen GTest::gtest_main)
target_compile_options(test_supplemental_geometry PRIVATE -Wall -Wextra)
add_test(NAME supplemental_geometry COMMAND test_supplemental_geometry)

# Optional direct-production preview replay; no copied or reimplemented tracker.
if(DEFINED PLANNER_SOURCE_ROOT)
  set(CONTROL_ROOT "${PLANNER_SOURCE_ROOT}/ros2_ws/src/racing_px4_control")
  foreach(target preview_tracker_replay test_preview_tracker_contract)
    if(target STREQUAL "preview_tracker_replay")
      set(source preview_tracker_replay.cpp)
    else()
      set(source test_preview_tracker_contract.cpp)
    endif()
    add_executable(${target} ${source} "${CONTROL_ROOT}/src/forward_gate_preview_tracker.cpp")
    target_include_directories(${target} PRIVATE "${CONTROL_ROOT}/include"
      "${PLANNER_SOURCE_ROOT}/ros2_ws/src/racing_planning/include")
    target_link_libraries(${target} PRIVATE Eigen3::Eigen)
    target_compile_options(${target} PRIVATE -Wall -Wextra)
  endforeach()
  target_link_libraries(test_preview_tracker_contract PRIVATE GTest::gtest_main)
  add_test(NAME preview_tracker_contract COMMAND test_preview_tracker_contract)
endif()

option(BUILD_ROS_IR_PREVIEW "Build diagnostic ROS image producer" OFF)
if(BUILD_ROS_IR_PREVIEW)
  find_package(ament_cmake REQUIRED)
  find_package(rclcpp REQUIRED)
  find_package(sensor_msgs REQUIRED)
  find_package(std_msgs REQUIRED)
  find_package(racing_interfaces REQUIRED)
  add_executable(ros_ir_preview ros_ir_preview_node.cpp)
  target_include_directories(ros_ir_preview PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" "${TEAMMATE_INCLUDE}" "${RACING_INCLUDE}")
  target_link_libraries(ros_ir_preview Eigen3::Eigen ${OpenCV_LIBS})
  ament_target_dependencies(ros_ir_preview rclcpp sensor_msgs std_msgs racing_interfaces)
  target_compile_options(ros_ir_preview PRIVATE -Wall -Wextra)
  add_executable(ros_preview_join ros_preview_join_node.cpp)
  ament_target_dependencies(ros_preview_join rclcpp racing_interfaces std_msgs)
  target_compile_options(ros_preview_join PRIVATE -Wall -Wextra)
  add_executable(test_preview_frame_join test_preview_frame_join.cpp)
  ament_target_dependencies(test_preview_frame_join racing_interfaces)
  target_link_libraries(test_preview_frame_join GTest::gtest_main)
  add_test(NAME preview_frame_join COMMAND test_preview_frame_join)

endif()

add_executable(test_compressed_depth_encoding test_compressed_depth_encoding.cpp)
target_link_libraries(test_compressed_depth_encoding PRIVATE GTest::gtest_main)
add_test(NAME compressed_depth_encoding COMMAND test_compressed_depth_encoding)
