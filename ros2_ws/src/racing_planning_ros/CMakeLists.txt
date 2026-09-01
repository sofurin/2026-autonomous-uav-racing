cmake_minimum_required(VERSION 3.8)
project(racing_planning_ros)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(racing_interfaces REQUIRED)
find_package(racing_planning REQUIRED)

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
  geometry_msgs
  racing_interfaces
  racing_planning
)

install(DIRECTORY include/ DESTINATION include)
install(
  TARGETS gate_observation_adapter
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_include_directories(include)
ament_export_dependencies(geometry_msgs racing_interfaces racing_planning)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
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
    geometry_msgs
    racing_interfaces
    racing_planning
  )
endif()

ament_package()
