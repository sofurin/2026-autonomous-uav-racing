cmake_minimum_required(VERSION 3.8)
project(racing_planning)

find_package(ament_cmake REQUIRED)
find_package(Boost REQUIRED)
find_package(Eigen3 3.3 REQUIRED NO_MODULE)

add_library(quintic_segment src/quintic_segment.cpp)
target_compile_features(quintic_segment PUBLIC cxx_std_17)
target_include_directories(
  quintic_segment
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_include_directories(quintic_segment PRIVATE ${Boost_INCLUDE_DIRS})

add_library(
  piecewise_quintic_trajectory
  src/piecewise_quintic_trajectory.cpp
)
target_compile_features(piecewise_quintic_trajectory PUBLIC cxx_std_17)
target_include_directories(
  piecewise_quintic_trajectory
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(piecewise_quintic_trajectory PUBLIC quintic_segment)

add_library(
  global_quintic_bspline_trajectory
  src/global_quintic_bspline_trajectory.cpp
)
target_compile_features(global_quintic_bspline_trajectory PUBLIC cxx_std_17)
target_include_directories(
  global_quintic_bspline_trajectory
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(
  global_quintic_bspline_trajectory
  PUBLIC piecewise_quintic_trajectory
)

add_library(
  global_spline_continuous_witness
  src/global_spline_continuous_witness.cpp
)
target_compile_features(global_spline_continuous_witness PUBLIC cxx_std_17)
if(MSVC)
  target_compile_options(global_spline_continuous_witness PRIVATE /fp:strict)
  target_compile_definitions(
    global_spline_continuous_witness
    PRIVATE RACING_PLANNING_STRICT_FP_CERTIFIER=1
  )
elseif(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(
    global_spline_continuous_witness
    PRIVATE
      -fno-fast-math
      -ffp-contract=off
  )
  target_compile_definitions(
    global_spline_continuous_witness
    PRIVATE RACING_PLANNING_STRICT_FP_CERTIFIER=1
  )
endif()
target_include_directories(
  global_spline_continuous_witness
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(
  global_spline_continuous_witness
  PUBLIC global_quintic_bspline_trajectory
)

add_library(pre_gate_reachability src/pre_gate_reachability.cpp)
target_compile_features(pre_gate_reachability PUBLIC cxx_std_17)
target_include_directories(
  pre_gate_reachability
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(
  pre_gate_reachability
  PUBLIC
    piecewise_quintic_trajectory
    quintic_segment
)

add_library(gate_track_manager src/gate_track_manager.cpp)
target_compile_features(gate_track_manager PUBLIC cxx_std_17)
if(MSVC)
  target_compile_options(gate_track_manager PRIVATE /fp:strict)
  target_compile_definitions(
    gate_track_manager PRIVATE RACING_PLANNING_STRICT_FP_TRACKER=1
  )
elseif(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(
    gate_track_manager
    PRIVATE
      -fno-fast-math
      -ffp-contract=off
  )
  target_compile_definitions(
    gate_track_manager PRIVATE RACING_PLANNING_STRICT_FP_TRACKER=1
  )
endif()
target_include_directories(
  gate_track_manager
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

add_library(serpentine_gate_selector src/serpentine_gate_selector.cpp)
target_compile_features(serpentine_gate_selector PUBLIC cxx_std_17)
if(MSVC)
  target_compile_options(serpentine_gate_selector PRIVATE /fp:strict)
  target_compile_definitions(
    serpentine_gate_selector PRIVATE RACING_PLANNING_STRICT_FP_SELECTOR=1
  )
elseif(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(
    serpentine_gate_selector
    PRIVATE
      -fno-fast-math
      -ffp-contract=off
  )
  target_compile_definitions(
    serpentine_gate_selector PRIVATE RACING_PLANNING_STRICT_FP_SELECTOR=1
  )
endif()
target_link_libraries(serpentine_gate_selector PUBLIC gate_track_manager)
target_include_directories(
  serpentine_gate_selector
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)

add_library(turnaround_evidence src/turnaround_evidence.cpp)
target_compile_features(turnaround_evidence PUBLIC cxx_std_17)
target_include_directories(
  turnaround_evidence
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(turnaround_evidence PUBLIC quintic_segment)

add_library(
  canonical_content_id
  src/canonical_content_id.cpp
  src/canonical_sha256.cpp
)
target_compile_features(canonical_content_id PUBLIC cxx_std_17)
target_include_directories(
  canonical_content_id
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
  PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src
)
target_link_libraries(
  canonical_content_id
  PUBLIC
    global_spline_continuous_witness
    turnaround_evidence
)

add_library(terminal_stop_candidate src/terminal_stop_candidate.cpp)
target_compile_features(terminal_stop_candidate PUBLIC cxx_std_17)
target_include_directories(
  terminal_stop_candidate
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(
  terminal_stop_candidate
  PUBLIC
    piecewise_quintic_trajectory
    turnaround_evidence
)

add_library(
  minimum_jerk_candidate_objects OBJECT
  src/minimum_jerk_candidate.cpp
)
target_compile_features(minimum_jerk_candidate_objects PRIVATE cxx_std_17)
set_target_properties(
  minimum_jerk_candidate_objects
  PROPERTIES POSITION_INDEPENDENT_CODE ON
)
target_include_directories(
  minimum_jerk_candidate_objects
  PRIVATE
    ${CMAKE_CURRENT_SOURCE_DIR}/include
    ${CMAKE_CURRENT_SOURCE_DIR}/src
    ${CMAKE_CURRENT_SOURCE_DIR}/third_party
)
target_link_libraries(minimum_jerk_candidate_objects PRIVATE Eigen3::Eigen)

add_library(
  minimum_jerk_candidate
  $<TARGET_OBJECTS:minimum_jerk_candidate_objects>
)
target_compile_features(minimum_jerk_candidate PUBLIC cxx_std_17)
target_include_directories(
  minimum_jerk_candidate
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(
  minimum_jerk_candidate
  PUBLIC piecewise_quintic_trajectory
)

add_library(
  global_spline_minimum_jerk_candidate_objects OBJECT
  src/global_spline_minimum_jerk_candidate.cpp
)
target_compile_features(
  global_spline_minimum_jerk_candidate_objects PRIVATE cxx_std_17
)
set_target_properties(
  global_spline_minimum_jerk_candidate_objects
  PROPERTIES POSITION_INDEPENDENT_CODE ON
)
target_include_directories(
  global_spline_minimum_jerk_candidate_objects
  PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(
  global_spline_minimum_jerk_candidate_objects
  PRIVATE Eigen3::Eigen
)

add_library(
  global_spline_minimum_jerk_candidate
  $<TARGET_OBJECTS:global_spline_minimum_jerk_candidate_objects>
)
target_compile_features(
  global_spline_minimum_jerk_candidate PUBLIC cxx_std_17
)
target_include_directories(
  global_spline_minimum_jerk_candidate
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(
  global_spline_minimum_jerk_candidate
  PUBLIC
    global_quintic_bspline_trajectory
    minimum_jerk_candidate
)

add_library(
  rolling_minco_shadow_request
  src/rolling_minco_shadow_request.cpp
)
target_compile_features(rolling_minco_shadow_request PUBLIC cxx_std_17)
if(MSVC)
  target_compile_options(
    rolling_minco_shadow_request
    PRIVATE
      /fp:strict
      /we4062
  )
elseif(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(
    rolling_minco_shadow_request
    PRIVATE
      -fno-fast-math
      -ffp-contract=off
      -Wswitch-enum
      -Werror=switch-enum
  )
endif()
target_include_directories(
  rolling_minco_shadow_request
  PUBLIC
    $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
    $<INSTALL_INTERFACE:include>
)
target_link_libraries(
  rolling_minco_shadow_request
  PUBLIC
    global_spline_minimum_jerk_candidate
    serpentine_gate_selector
)

install(DIRECTORY include/ DESTINATION include)
install(
  FILES third_party/gcopter_minco_e0444f6/LICENSE
  DESTINATION share/${PROJECT_NAME}/licenses
  RENAME GCOPTER-MIT.txt
)
install(
  TARGETS
    quintic_segment
    piecewise_quintic_trajectory
    global_quintic_bspline_trajectory
    global_spline_continuous_witness
    pre_gate_reachability
    gate_track_manager
    serpentine_gate_selector
    turnaround_evidence
    canonical_content_id
    terminal_stop_candidate
    minimum_jerk_candidate
    global_spline_minimum_jerk_candidate
    rolling_minco_shadow_request
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
# Legacy aggregate consumers receive static archives in consumer-first order.
# Exported CMake targets additionally retain their transitive link interfaces.
ament_export_libraries(
  rolling_minco_shadow_request
  global_spline_minimum_jerk_candidate
  minimum_jerk_candidate
  canonical_content_id
  global_spline_continuous_witness
  global_quintic_bspline_trajectory
  terminal_stop_candidate
  pre_gate_reachability
  piecewise_quintic_trajectory
  turnaround_evidence
  quintic_segment
  gate_track_manager
  serpentine_gate_selector
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_quintic_segment test/test_quintic_segment.cpp)
  target_link_libraries(test_quintic_segment quintic_segment)

  ament_add_gtest(
    test_piecewise_quintic_trajectory
    test/test_piecewise_quintic_trajectory.cpp
  )
  target_link_libraries(
    test_piecewise_quintic_trajectory
    piecewise_quintic_trajectory
  )

  ament_add_gtest(
    test_global_quintic_bspline_trajectory
    test/test_global_quintic_bspline_trajectory.cpp
  )
  target_link_libraries(
    test_global_quintic_bspline_trajectory
    global_quintic_bspline_trajectory
  )

  ament_add_gtest(
    test_global_spline_continuous_witness
    test/test_global_spline_continuous_witness.cpp
  )
  target_link_libraries(
    test_global_spline_continuous_witness
    global_spline_continuous_witness
  )

  ament_add_gtest(
    test_pre_gate_reachability
    test/test_pre_gate_reachability.cpp
  )
  target_link_libraries(
    test_pre_gate_reachability
    pre_gate_reachability
  )

  ament_add_gtest(
    test_terminal_stop_candidate
    test/test_terminal_stop_candidate.cpp
  )
  target_link_libraries(
    test_terminal_stop_candidate
    terminal_stop_candidate
  )

  ament_add_gtest(
    test_minimum_jerk_candidate
    test/test_minimum_jerk_candidate.cpp
  )
  target_link_libraries(
    test_minimum_jerk_candidate
    minimum_jerk_candidate
    pre_gate_reachability
  )

  ament_add_gtest(
    test_global_spline_minimum_jerk_candidate
    test/test_global_spline_minimum_jerk_candidate.cpp
  )
  target_link_libraries(
    test_global_spline_minimum_jerk_candidate
    global_spline_minimum_jerk_candidate
  )

  ament_add_gtest(
    test_rolling_minco_shadow_request
    test/test_rolling_minco_shadow_request.cpp
  )
  target_link_libraries(
    test_rolling_minco_shadow_request
    rolling_minco_shadow_request
  )

  ament_add_gtest(test_gate_track_manager test/test_gate_track_manager.cpp)
  target_link_libraries(test_gate_track_manager gate_track_manager)

  ament_add_gtest(
    test_serpentine_gate_selector
    test/test_serpentine_gate_selector.cpp
  )
  target_link_libraries(test_serpentine_gate_selector serpentine_gate_selector)

  ament_add_gtest(
    test_turnaround_evidence
    test/test_turnaround_evidence.cpp
  )
  target_link_libraries(test_turnaround_evidence turnaround_evidence)

  ament_add_gtest(test_canonical_sha256 test/test_canonical_sha256.cpp)
  target_include_directories(
    test_canonical_sha256
    PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src
  )
  target_link_libraries(test_canonical_sha256 canonical_content_id)

  ament_add_gtest(
    test_canonical_content_id
    test/test_canonical_content_id.cpp
  )
  target_link_libraries(test_canonical_content_id canonical_content_id)
endif()

ament_package()
