# Runs the node NODE with the parameter file of CASE and fails unless it exits with EXPECTED.
# cmake -P passes NODE, CASE, EXPECTED, WORK_DIR and CONFIG (the parameter file of the node).
#
#   missing         a parameter file that does not exist
#   malformed       a parameter file that is not TOML
#   unknowntracker  a name in trackers that no tracker has
#   nonulltracker   null_tracker names a tracker that is not in trackers
#   duplicate       a tracker listed twice
#   zerospeed       horizontal_speed = 0, which LineTracker divides by
#   textrate        tracker_loop_rate written as text
#   missingvalue    tracker_loop_rate absent
#   unreadkey       a key that nothing reads
#   noport          the table of the trigger renamed, so the trigger has no topic
#   secondargument  a second command line argument (exit 2)
#
# A configuration refused before the run is exit 78 (hypha::kExitConfiguration), which a supervisor
# never restarts; 70 would be restarted without end.

get_filename_component(node_name "${NODE}" NAME)
set(parameter_file "${WORK_DIR}/${node_name}_${CASE}.toml")
file(REMOVE "${parameter_file}")
file(READ "${CONFIG}" parameters)
set(arguments "${parameter_file}")

function(replace_once from to)
  string(FIND "${parameters}" "${from}" at)
  if(at EQUAL -1)
    message(FATAL_ERROR "the parameter file has no '${from}'")
  endif()
  string(REPLACE "${from}" "${to}" parameters "${parameters}")
  set(parameters "${parameters}" PARENT_SCOPE)
endfunction()

if(CASE STREQUAL "malformed")
  file(WRITE "${parameter_file}" "trackers = \n[unterminated\n")
elseif(CASE STREQUAL "unknowntracker")
  replace_once("trackers = [\"NullTracker\", \"LineTracker\"]" "trackers = [\"NullTracker\", \"NoSuchTracker\"]")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "nonulltracker")
  replace_once("null_tracker = \"NullTracker\"" "null_tracker = \"LandoffTracker\"")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "duplicate")
  replace_once("trackers = [\"NullTracker\", \"LineTracker\"]" "trackers = [\"NullTracker\", \"LineTracker\", \"NullTracker\"]")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "zerospeed")
  replace_once("horizontal_speed = 3.0" "horizontal_speed = 0.0")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "textrate")
  replace_once("tracker_loop_rate = 100" "tracker_loop_rate = \"100\"")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "missingvalue")
  replace_once("tracker_loop_rate = 100" "")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "unreadkey")
  file(WRITE "${parameter_file}" "enable_profiler = false\n${parameters}")
elseif(CASE STREQUAL "noport")
  replace_once("[ports.inputs.uav_state]" "[ports.inputs.uav_stat]")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "secondargument")
  file(WRITE "${parameter_file}" "${parameters}")
  list(APPEND arguments "${parameter_file}")
elseif(NOT CASE STREQUAL "missing")
  message(FATAL_ERROR "unknown case '${CASE}'")
endif()

execute_process(
  COMMAND "${NODE}" ${arguments}
  RESULT_VARIABLE exit_code
  OUTPUT_VARIABLE output
  ERROR_VARIABLE output
  TIMEOUT 30
)
file(REMOVE "${parameter_file}")
if(NOT exit_code STREQUAL "${EXPECTED}")
  message(FATAL_ERROR "${node_name} ${CASE}: exit code '${exit_code}', expected ${EXPECTED}\n${output}")
endif()
