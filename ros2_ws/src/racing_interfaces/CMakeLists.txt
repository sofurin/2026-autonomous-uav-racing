cmake_minimum_required(VERSION 3.8)
project(racing_interfaces)

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/GateDetection.msg"
  "msg/GateDetectionArray.msg"
  "msg/PlannerShadowSelection.msg"
  DEPENDENCIES geometry_msgs sensor_msgs std_msgs
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(
    test_planner_shadow_selection_contract
    test/test_planner_shadow_selection_contract.py
    TIMEOUT 30
  )
endif()

ament_export_dependencies(rosidl_default_runtime)
ament_package()
