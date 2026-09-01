if(NOT DEFINED NM_EXECUTABLE OR NM_EXECUTABLE STREQUAL "")
  message(FATAL_ERROR "NM_EXECUTABLE is required")
endif()
if(NOT DEFINED ADAPTER_ARCHIVE OR NOT EXISTS "${ADAPTER_ARCHIVE}")
  message(FATAL_ERROR "ADAPTER_ARCHIVE does not exist: ${ADAPTER_ARCHIVE}")
endif()

execute_process(
  COMMAND "${NM_EXECUTABLE}" -g -C "${ADAPTER_ARCHIVE}"
  RESULT_VARIABLE nm_result
  OUTPUT_VARIABLE global_symbols
  ERROR_VARIABLE nm_error
)
if(NOT nm_result EQUAL 0)
  message(FATAL_ERROR "nm failed (${nm_result}): ${nm_error}")
endif()

string(
  FIND
  "${global_symbols}"
  "racing_planning_ros::detail::try_make_planner_shadow_selection("
  raw_symbol_offset
)
if(NOT raw_symbol_offset EQUAL -1)
  message(FATAL_ERROR
    "production adapter exports the raw five-argument shadow conversion seam")
endif()
