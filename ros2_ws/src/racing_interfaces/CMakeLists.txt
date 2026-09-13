cmake_minimum_required(VERSION 3.8)
project(racing_interfaces)

find_package(ament_cmake REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GateDetection.msg"
  "msg/GateDetectionArray.msg"
  "msg/PartialPassageAssessment.msg"
  "msg/PartialPassageAssessmentBatch.msg"
  "msg/FrameBoundaryDiagnostic.msg"
  "msg/PartialPassageShadow.msg"
  "msg/PartialPassageMincoShadow.msg"
  "msg/NominalApertureBudget.msg"
  "msg/FullPassageSource.msg"
  "msg/UnifiedPassageTrack.msg"
  "msg/UnifiedPassageShadow.msg"
  "msg/PlannerShadowSelection.msg"
  "msg/PlannerPreviewScope.msg"
  "msg/RollingMincoShadowResult.msg"
  DEPENDENCIES builtin_interfaces geometry_msgs sensor_msgs std_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(
    test_planner_shadow_selection_contract
    test/test_planner_shadow_selection_contract.py
    TIMEOUT 30
  )
  ament_add_pytest_test(
    test_rolling_minco_shadow_result_contract
    test/test_rolling_minco_shadow_result_contract.py
    TIMEOUT 30
  )
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
