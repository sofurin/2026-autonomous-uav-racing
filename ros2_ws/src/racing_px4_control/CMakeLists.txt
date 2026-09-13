cmake_minimum_required(VERSION 3.8)
project(racing_px4_control)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(racing_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(racing_planning REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)

add_library(mission_controller src/mission_controller.cpp src/first_gate_crossing.cpp src/first_gate_approach.cpp src/planner_crossing.cpp src/aperture_region_crossing.cpp src/remembered_aperture.cpp src/two_gate_preview.cpp src/stopping_tail_preview.cpp src/forward_gate_preview_tracker.cpp src/candidate_gate_approach.cpp)
target_compile_features(mission_controller PUBLIC cxx_std_17)
target_sources(mission_controller PRIVATE src/joint_aperture_execution.cpp)
target_sources(mission_controller PRIVATE src/joint_aperture_mission.cpp)
ament_target_dependencies(mission_controller racing_planning)
target_link_libraries(mission_controller Eigen3::Eigen)
target_include_directories(
  mission_controller
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

add_executable(offboard_mission src/offboard_mission_node.cpp)
target_compile_features(offboard_mission PUBLIC cxx_std_17)
target_link_libraries(offboard_mission mission_controller)
ament_target_dependencies(offboard_mission geometry_msgs sensor_msgs nav_msgs px4_msgs racing_interfaces rclcpp std_msgs std_srvs)

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(
  TARGETS mission_controller
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(TARGETS offboard_mission DESTINATION lib/${PROJECT_NAME})

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(geometry_msgs px4_msgs racing_planning rclcpp std_msgs std_srvs)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  add_executable(dump_joint_trajectory_fixture test/dump_joint_trajectory_fixture.cpp)
  target_link_libraries(dump_joint_trajectory_fixture mission_controller)
  ament_add_gtest(test_joint_aperture_execution test/test_joint_aperture_execution.cpp)
  target_link_libraries(test_joint_aperture_execution mission_controller)
  ament_add_gtest(test_physical_planner_frame test/test_physical_planner_frame.cpp)
  target_link_libraries(test_physical_planner_frame mission_controller)
  target_compile_definitions(test_physical_planner_frame PRIVATE
    PHYSICAL_FRAME_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/test/data/physical_frame_20260912.txt")
  ament_add_gtest(test_aperture_region_crossing test/test_aperture_region_crossing.cpp)
  target_link_libraries(test_aperture_region_crossing mission_controller)
  ament_add_gtest(test_first_gate_target_view test/test_first_gate_target_view.cpp)
  target_compile_definitions(test_first_gate_target_view PRIVATE
    FIRST_GATE_GEOMETRY_FIXTURE="${CMAKE_CURRENT_SOURCE_DIR}/test/data/first_gate_20260912_geometry.txt")
  target_link_libraries(test_first_gate_target_view mission_controller)
  ament_add_gtest(test_first_gate_height_fallback test/test_first_gate_height_fallback.cpp)
  target_link_libraries(test_first_gate_height_fallback mission_controller)
  ament_add_gtest(test_first_gate_evidence test/test_first_gate_evidence.cpp)
  target_link_libraries(test_first_gate_evidence mission_controller)
  ament_add_gtest(test_first_gate_approach test/test_first_gate_approach.cpp)
  target_link_libraries(test_first_gate_approach mission_controller)
  ament_add_gtest(test_source_frame_queue test/test_source_frame_queue.cpp)
  target_link_libraries(test_source_frame_queue mission_controller)
  ament_add_gtest(test_mission_controller test/test_mission_controller.cpp)
  target_link_libraries(test_mission_controller mission_controller)
  ament_add_gtest(test_six_gate_mission test/test_six_gate_mission.cpp)
  target_link_libraries(test_six_gate_mission mission_controller)
  ament_add_gtest(test_planner_tracking_regression test/analysis_tracking_components.cpp)
  target_compile_definitions(test_planner_tracking_regression PRIVATE RACING_TRACKING_FEEDBACK_CANDIDATE)
  target_link_libraries(test_planner_tracking_regression mission_controller)
  ament_add_gtest(test_planner_tracking_feedback test/test_planner_tracking_feedback.cpp)
  target_link_libraries(test_planner_tracking_feedback mission_controller)
  add_executable(analyze_two_gate_preview test/analyze_two_gate_preview.cpp)
  target_link_libraries(analyze_two_gate_preview mission_controller)
  ament_add_gtest(test_two_gate_preview test/test_two_gate_preview.cpp)
  target_link_libraries(test_two_gate_preview mission_controller)
  target_compile_definitions(test_two_gate_preview PRIVATE RACING_PREVIEW_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/test/data/two_gate_1728_preview.txt")
  ament_add_gtest(test_planner_crossing test/test_planner_crossing.cpp)
  target_link_libraries(test_planner_crossing mission_controller)
  ament_add_gtest(test_recorded_planner_crossing test/test_recorded_planner_crossing.cpp)
  target_link_libraries(test_recorded_planner_crossing mission_controller)
endif()

ament_package()
