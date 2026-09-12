cmake_minimum_required(VERSION 3.8)
project(racing_planning_ros)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(racing_interfaces REQUIRED)
find_package(racing_planning REQUIRED)
find_package(racing_perception_cpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(gate_observation_adapter src/gate_observation_adapter.cpp)
target_compile_features(gate_observation_adapter PUBLIC cxx_std_17)
if(MSVC)
  target_compile_options(gate_observation_adapter PRIVATE /fp:strict)
  target_compile_definitions(
    gate_observation_adapter
    PRIVATE RACING_PLANNING_ROS_STRICT_FP_ADAPTER=1
  )
elseif(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(
    gate_observation_adapter
    PRIVATE
      -fno-fast-math
      -ffp-contract=off
  )
  target_compile_definitions(
    gate_observation_adapter
    PRIVATE RACING_PLANNING_ROS_STRICT_FP_ADAPTER=1
  )
endif()
target_include_directories(
  gate_observation_adapter
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
ament_target_dependencies(
  gate_observation_adapter
  builtin_interfaces
  geometry_msgs
  racing_interfaces
  racing_planning
  std_msgs
)

add_library(
  openvins_event_state_parser
  src/openvins_event_state_parser.cpp
)
target_compile_features(openvins_event_state_parser PUBLIC cxx_std_17)
if(MSVC)
  target_compile_options(openvins_event_state_parser PRIVATE /fp:strict)
elseif(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(
    openvins_event_state_parser
    PRIVATE
      -fno-fast-math
      -ffp-contract=off
  )
endif()
target_include_directories(
  openvins_event_state_parser
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(openvins_event_state_parser Eigen3::Eigen)
ament_target_dependencies(
  openvins_event_state_parser
  builtin_interfaces
  geometry_msgs
  nav_msgs
  racing_interfaces
  racing_planning
  std_msgs
)

add_library(gate_track_event_snapshot src/gate_track_event_snapshot.cpp)
target_compile_features(gate_track_event_snapshot PUBLIC cxx_std_17)
target_include_directories(
  gate_track_event_snapshot
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(gate_track_event_snapshot gate_observation_adapter)
ament_target_dependencies(
  gate_track_event_snapshot
  builtin_interfaces
  racing_planning
  std_msgs
)

add_library(
  planner_shadow_selection_adapter
  src/planner_shadow_selection_adapter.cpp
)
target_compile_features(planner_shadow_selection_adapter PUBLIC cxx_std_17)
if(MSVC)
  target_compile_options(planner_shadow_selection_adapter PRIVATE /we4062)
elseif(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(
    planner_shadow_selection_adapter
    PRIVATE
      -Wswitch-enum
      -Werror=switch-enum
  )
endif()
target_include_directories(
  planner_shadow_selection_adapter
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(
  planner_shadow_selection_adapter
  gate_track_event_snapshot
)
ament_target_dependencies(
  planner_shadow_selection_adapter
  builtin_interfaces
  racing_interfaces
  racing_planning
  std_msgs
)

add_library(
  rolling_minco_shadow_result_adapter
  src/rolling_minco_shadow_result_adapter.cpp
)
target_compile_features(
  rolling_minco_shadow_result_adapter PUBLIC cxx_std_17
)
if(MSVC)
  target_compile_options(rolling_minco_shadow_result_adapter PRIVATE /we4062)
elseif(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(
    rolling_minco_shadow_result_adapter
    PRIVATE
      -Wswitch-enum
      -Werror=switch-enum
  )
endif()
target_include_directories(
  rolling_minco_shadow_result_adapter
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(
  rolling_minco_shadow_result_adapter
  gate_track_event_snapshot
)
ament_target_dependencies(
  rolling_minco_shadow_result_adapter
  builtin_interfaces
  geometry_msgs
  racing_interfaces
  racing_planning
  std_msgs
)

add_library(
  rolling_minco_shadow_event_builder
  src/rolling_minco_shadow_event_builder.cpp
)
target_compile_features(
  rolling_minco_shadow_event_builder PUBLIC cxx_std_17
)
target_include_directories(
  rolling_minco_shadow_event_builder
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(
  rolling_minco_shadow_event_builder
  gate_track_event_snapshot
  openvins_event_state_parser
)
ament_target_dependencies(
  rolling_minco_shadow_event_builder
  racing_planning
  std_msgs
)

add_executable(
  rolling_minco_shadow_node
  src/rolling_minco_shadow_node.cpp
)
target_compile_features(rolling_minco_shadow_node PUBLIC cxx_std_17)
target_link_libraries(
  rolling_minco_shadow_node
  gate_observation_adapter
  gate_track_event_snapshot
  openvins_event_state_parser
  planner_shadow_selection_adapter
  rolling_minco_shadow_event_builder
  rolling_minco_shadow_result_adapter
)
ament_target_dependencies(
  rolling_minco_shadow_node
  builtin_interfaces
  geometry_msgs
  nav_msgs
  racing_interfaces
  racing_planning
  rcl_interfaces
  rclcpp
  std_msgs
)

add_executable(frame_boundary_diagnostic src/frame_boundary_diagnostic_node.cpp)
target_link_libraries(frame_boundary_diagnostic openvins_event_state_parser Eigen3::Eigen)
ament_target_dependencies(frame_boundary_diagnostic
  racing_perception_cpp racing_interfaces rclcpp sensor_msgs nav_msgs std_msgs rcl_interfaces)
install(TARGETS frame_boundary_diagnostic DESTINATION lib/${PROJECT_NAME})

add_executable(offline_frame_recovery_preview tools/offline_frame_recovery_preview.cpp)
target_link_libraries(offline_frame_recovery_preview openvins_event_state_parser Eigen3::Eigen)
ament_target_dependencies(offline_frame_recovery_preview racing_interfaces racing_perception_cpp)

add_library(partial_passage_continuity src/partial_passage_continuity.cpp)
target_include_directories(partial_passage_continuity PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(partial_passage_continuity openvins_event_state_parser Eigen3::Eigen)
ament_target_dependencies(partial_passage_continuity racing_interfaces nav_msgs)
add_executable(partial_passage_shadow_node src/partial_passage_shadow_node.cpp)
add_library(partial_passage_minco src/partial_passage_minco.cpp)
add_library(partial_passage_minco_bridge src/partial_passage_minco_bridge.cpp)
add_library(partial_full_association_probe src/partial_full_association_probe.cpp)
add_library(conditional_region_overlap src/conditional_region_overlap.cpp)
add_library(world_passage_region src/world_passage_region.cpp)
add_library(unified_passage_store src/unified_passage_store.cpp)
add_library(unified_passage_observation src/unified_passage_observation.cpp)
add_library(unified_passage_minco src/unified_passage_minco.cpp)
add_executable(unified_passage_shadow_node src/unified_passage_shadow_node.cpp)
add_executable(offline_minco_resolve tools/offline_minco_resolve.cpp)
ament_target_dependencies(offline_minco_resolve racing_planning)
target_link_libraries(unified_passage_shadow_node unified_passage_minco)
ament_target_dependencies(unified_passage_shadow_node rclcpp std_msgs nav_msgs racing_interfaces)
install(TARGETS unified_passage_shadow_node DESTINATION lib/${PROJECT_NAME})
target_link_libraries(unified_passage_minco unified_passage_observation)
ament_target_dependencies(unified_passage_minco racing_interfaces racing_planning)
target_link_libraries(unified_passage_observation unified_passage_store partial_passage_continuity gate_observation_adapter)
target_link_libraries(unified_passage_store world_passage_region)
ament_target_dependencies(unified_passage_store racing_interfaces)
target_include_directories(world_passage_region PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(world_passage_region std_msgs)
target_link_libraries(world_passage_region conditional_region_overlap Eigen3::Eigen)
target_link_libraries(partial_passage_continuity world_passage_region)
target_include_directories(conditional_region_overlap PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_include_directories(partial_full_association_probe PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(partial_full_association_probe racing_planning)
target_link_libraries(partial_passage_minco_bridge partial_passage_minco
  partial_full_association_probe conditional_region_overlap gate_observation_adapter)
ament_target_dependencies(partial_passage_minco_bridge rclcpp std_msgs racing_interfaces)
target_link_libraries(rolling_minco_shadow_node partial_passage_minco_bridge)
target_link_libraries(partial_passage_minco partial_passage_continuity)
ament_target_dependencies(partial_passage_minco racing_interfaces racing_planning)
target_link_libraries(partial_passage_shadow_node partial_passage_continuity)
ament_target_dependencies(partial_passage_shadow_node racing_interfaces nav_msgs rclcpp std_msgs rcl_interfaces)

install(DIRECTORY include/ DESTINATION include)
install(
  TARGETS
    partial_passage_minco
    partial_passage_minco_bridge
    partial_full_association_probe
    conditional_region_overlap
    world_passage_region
    unified_passage_store
    unified_passage_observation
    unified_passage_minco
    partial_passage_continuity
    gate_observation_adapter
    gate_track_event_snapshot
    openvins_event_state_parser
    planner_shadow_selection_adapter
    rolling_minco_shadow_event_builder
    rolling_minco_shadow_result_adapter
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
install(
  TARGETS rolling_minco_shadow_node partial_passage_shadow_node
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(
  DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
  PATTERN "__pycache__" EXCLUDE
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(
  Eigen3
  geometry_msgs
  nav_msgs
  builtin_interfaces
  racing_interfaces
  racing_planning
  racing_perception_cpp
  rcl_interfaces
  rclcpp
  std_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_frame_recovery_preview test/test_frame_recovery_preview.cpp)
  target_include_directories(test_frame_recovery_preview PRIVATE include)
  target_link_libraries(test_frame_recovery_preview Eigen3::Eigen)
  ament_target_dependencies(test_frame_recovery_preview racing_interfaces racing_perception_cpp)
  ament_add_gtest(test_mission_preview_scope test/test_mission_preview_scope.cpp)
  target_include_directories(test_mission_preview_scope PRIVATE include)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(test_recovery_space_witness tools/test_recovery_space_witness.py)
  add_test(NAME test_frame_boundary_diagnostic_runtime
    COMMAND ${Python3_EXECUTABLE}
      ${CMAKE_CURRENT_SOURCE_DIR}/test/frame_boundary_diagnostic_runtime.py
      --executable $<TARGET_FILE:frame_boundary_diagnostic>
      --output ${CMAKE_CURRENT_BINARY_DIR}/frame_boundary_diagnostic_runtime)
  set_tests_properties(test_frame_boundary_diagnostic_runtime PROPERTIES
    TIMEOUT 40 RUN_SERIAL TRUE
    ENVIRONMENT "ROS_DOMAIN_ID=186;ROS_LOCALHOST_ONLY=1")

  ament_add_gtest(test_partial_passage_continuity test/test_partial_passage_continuity.cpp)
  ament_add_gtest(test_partial_passage_minco test/test_partial_passage_minco.cpp)
  ament_add_gtest(test_partial_full_association_probe test/test_partial_full_association_probe.cpp)
  ament_add_gtest(test_conditional_region_overlap test/test_conditional_region_overlap.cpp)
  ament_add_gtest(test_world_passage_region test/test_world_passage_region.cpp)
  ament_add_gtest(test_unified_passage_store test/test_unified_passage_store.cpp)
  ament_add_gtest(test_unified_passage_observation test/test_unified_passage_observation.cpp)
  ament_add_gtest(test_unified_passage_minco test/test_unified_passage_minco.cpp)
  target_link_libraries(test_unified_passage_minco unified_passage_minco)
  target_link_libraries(test_unified_passage_observation unified_passage_observation)
  target_link_libraries(test_unified_passage_store unified_passage_store)
  target_link_libraries(test_world_passage_region world_passage_region)
  target_link_libraries(test_conditional_region_overlap conditional_region_overlap)
  target_link_libraries(test_partial_full_association_probe partial_full_association_probe)
  target_link_libraries(test_partial_passage_minco partial_passage_minco)
  ament_target_dependencies(test_partial_passage_minco racing_interfaces nav_msgs)
  target_link_libraries(test_partial_passage_continuity partial_passage_continuity)
  ament_target_dependencies(test_partial_passage_continuity racing_interfaces nav_msgs)

  ament_add_pytest_test(
    test_rolling_minco_shadow_node_contract
    test/test_rolling_minco_shadow_node_contract.py
  )
  ament_add_gtest(
    test_gate_observation_adapter
    test/test_gate_observation_adapter.cpp
  )
  target_link_libraries(
    test_gate_observation_adapter
    gate_observation_adapter
  )
  ament_target_dependencies(
    test_gate_observation_adapter
    builtin_interfaces
    geometry_msgs
    racing_interfaces
    racing_planning
  )

  ament_add_gtest(
    test_planner_shadow_selection_adapter
    test/test_planner_shadow_selection_adapter.cpp
  )
  target_link_libraries(
    test_planner_shadow_selection_adapter
    planner_shadow_selection_adapter
  )
  target_include_directories(
    test_planner_shadow_selection_adapter
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src
  )
  ament_target_dependencies(
    test_planner_shadow_selection_adapter
    builtin_interfaces
    racing_interfaces
    racing_planning
    std_msgs
  )

  ament_add_gtest(
    test_gate_track_event_snapshot
    test/test_gate_track_event_snapshot.cpp
  )
  target_link_libraries(
    test_gate_track_event_snapshot
    gate_observation_adapter
    gate_track_event_snapshot
    planner_shadow_selection_adapter
  )
  ament_target_dependencies(
    test_gate_track_event_snapshot
    builtin_interfaces
    geometry_msgs
    racing_interfaces
    racing_planning
    std_msgs
  )

  ament_add_gtest(
    test_rolling_minco_shadow_result_adapter
    test/test_rolling_minco_shadow_result_adapter.cpp
  )
  target_link_libraries(
    test_rolling_minco_shadow_result_adapter
    rolling_minco_shadow_result_adapter
  )
  ament_target_dependencies(
    test_rolling_minco_shadow_result_adapter
    builtin_interfaces
    geometry_msgs
    racing_interfaces
    racing_planning
    std_msgs
  )

  ament_add_gtest(
    test_openvins_event_state_parser
    test/test_openvins_event_state_parser.cpp
  )
  ament_target_dependencies(
    test_openvins_event_state_parser
    builtin_interfaces
    geometry_msgs
    nav_msgs
    racing_planning
    std_msgs
  )
  target_link_libraries(
    test_openvins_event_state_parser
    openvins_event_state_parser
  )

  ament_add_gtest(
    test_rolling_minco_shadow_event_builder
    test/test_rolling_minco_shadow_event_builder.cpp
  )
  target_link_libraries(
    test_rolling_minco_shadow_event_builder
    gate_observation_adapter
    gate_track_event_snapshot
    openvins_event_state_parser
    rolling_minco_shadow_event_builder
  )
  ament_target_dependencies(
    test_rolling_minco_shadow_event_builder
    builtin_interfaces
    geometry_msgs
    nav_msgs
    racing_interfaces
    racing_planning
    std_msgs
  )

  if(CMAKE_NM)
    add_test(
      NAME test_planner_shadow_selection_no_exported_raw_symbol
      COMMAND
        ${CMAKE_COMMAND}
        -DNM_EXECUTABLE=${CMAKE_NM}
        -DADAPTER_ARCHIVE=$<TARGET_FILE:planner_shadow_selection_adapter>
        -P
        ${CMAKE_CURRENT_SOURCE_DIR}/test/assert_no_exported_raw_shadow_symbol.cmake
    )
  endif()
endif()

ament_package()
