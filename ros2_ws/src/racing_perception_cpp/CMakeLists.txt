cmake_minimum_required(VERSION 3.8)
project(racing_perception_cpp)

# Real-time perception must not silently use an unoptimized single-config build.
# Keep explicitly requested Debug/RelWithDebInfo and multi-config builds intact.
if(NOT CMAKE_BUILD_TYPE AND NOT CMAKE_CONFIGURATION_TYPES)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(geometry_msgs REQUIRED)
find_package(racing_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(depth_frame_proposals STATIC src/depth_frame_proposals.cpp)
target_include_directories(depth_frame_proposals PUBLIC
  ${EIGEN3_INCLUDE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_include_directories(depth_frame_proposals PRIVATE ${OpenCV_INCLUDE_DIRS})
target_link_libraries(depth_frame_proposals ${OpenCV_LIBS})

add_executable(square_gate_detector src/square_gate_detector_node.cpp)
target_link_libraries(square_gate_detector depth_frame_proposals)
target_include_directories(square_gate_detector PUBLIC
  ${EIGEN3_INCLUDE_DIR}
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
ament_target_dependencies(square_gate_detector
  geometry_msgs racing_interfaces rclcpp sensor_msgs std_msgs
)
install(TARGETS square_gate_detector DESTINATION lib/${PROJECT_NAME})
add_executable(partial_passage_assessment src/partial_passage_assessment_node.cpp)
target_include_directories(partial_passage_assessment PRIVATE
  ${EIGEN3_INCLUDE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/include)
ament_target_dependencies(partial_passage_assessment
  geometry_msgs racing_interfaces rclcpp sensor_msgs std_msgs)
install(TARGETS partial_passage_assessment DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_depth_frame_proposals test/test_depth_frame_proposals.cpp)
  target_link_libraries(test_depth_frame_proposals depth_frame_proposals)
  target_compile_definitions(test_depth_frame_proposals PRIVATE
    RACING_PERCEPTION_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures")
  ament_add_gtest(test_partial_passage_products test/test_partial_passage_products.cpp)
  target_include_directories(test_partial_passage_products PRIVATE ${EIGEN3_INCLUDE_DIR} ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_target_dependencies(test_partial_passage_products geometry_msgs racing_interfaces std_msgs)
  ament_add_gtest(test_processing_rate_limiter test/test_processing_rate_limiter.cpp)
  target_include_directories(test_processing_rate_limiter PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
  ament_add_gtest(test_detector test/test_detector.cpp
    test/test_partial_continuation.cpp test/test_ring_continuation.cpp test/test_clipped_ring.cpp
    test/test_frame_components.cpp test/test_clipped_frame.cpp
      test/test_modeled_frame.cpp test/test_passage_region.cpp
      test/test_passage_freshness.cpp test/test_partial_passage_geometry.cpp
      test/test_partial_transition_guards.cpp test/test_beam_direction.cpp
      test/test_frame_boundary_observation.cpp test/test_frame_boundary_tracker.cpp
      test/test_frame_view_requirement.cpp)
  target_include_directories(test_detector PRIVATE
    ${EIGEN3_INCLUDE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  target_compile_definitions(test_detector PRIVATE
    RACING_PERCEPTION_TEST_DATA_DIR="${CMAKE_CURRENT_SOURCE_DIR}/test/fixtures"
  )
  ament_add_gtest(test_gate_detection_batch test/test_gate_detection_batch.cpp)
  target_include_directories(test_gate_detection_batch PRIVATE
    ${EIGEN3_INCLUDE_DIR}
    ${CMAKE_CURRENT_SOURCE_DIR}/include
  )
  ament_target_dependencies(test_gate_detection_batch
    geometry_msgs racing_interfaces sensor_msgs std_msgs
  )
endif()

ament_export_include_directories(include)
ament_package()
