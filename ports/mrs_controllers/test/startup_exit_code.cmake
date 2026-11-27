# Runs the node NODE with the parameter file of CASE and fails unless it exits with EXPECTED.
# cmake -P passes NODE, CASE, EXPECTED, WORK_DIR and CONFIG (the parameter file of the node).
#
#   missing            a parameter file that does not exist
#   malformed          a parameter file that is not TOML
#   unknowncontroller  a name in controllers that no controller has
#   nocontroller       controllers is empty
#   duplicate          a controller listed twice
#   zerogain           attitude_controller.gains.kp = 0, which no controller can level the UAV with
#   badpercentage      initial_throttle_percentage above 1
#   textrate           throttle_decrease_rate written as text
#   missingvalue       throttle_decrease_rate absent
#   unreadkey          a key that nothing reads
#   noport             the table of the trigger renamed, so the trigger has no topic
#   nomodality         the hardware API accepts no modality
#   othermodality      the highest modality the hardware API accepts is not the attitude rate the host sends
#   zeromass           uav_mass = 0
#   noconstraint       a key of default_constraints absent
#   secondargument     a second command line argument (exit 2)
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
  file(WRITE "${parameter_file}" "controllers = \n[unterminated\n")
elseif(CASE STREQUAL "unknowncontroller")
  replace_once("controllers = [\"FailsafeController\"]" "controllers = [\"NoSuchController\"]")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "nocontroller")
  replace_once("controllers = [\"FailsafeController\"]" "controllers = []")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "duplicate")
  replace_once("controllers = [\"FailsafeController\"]" "controllers = [\"FailsafeController\", \"FailsafeController\"]")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "zerogain")
  replace_once("kp = 3.0" "kp = 0.0")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "badpercentage")
  replace_once("initial_throttle_percentage = 0.98" "initial_throttle_percentage = 1.5")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "textrate")
  replace_once("throttle_decrease_rate = 0.015" "throttle_decrease_rate = \"0.015\"")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "missingvalue")
  replace_once("throttle_decrease_rate = 0.015" "")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "unreadkey")
  file(WRITE "${parameter_file}" "enable_profiler = false\n${parameters}")
elseif(CASE STREQUAL "noport")
  replace_once("[ports.inputs.uav_state]" "[ports.inputs.uav_stat]")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "nomodality")
  replace_once("attitude_rate = true" "attitude_rate = false")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "othermodality")
  replace_once("attitude_rate = true" "attitude_rate = true\nattitude = true")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "zeromass")
  replace_once("uav_mass = 2.0" "uav_mass = 0.0")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "noconstraint")
  replace_once("tilt = 60.0" "")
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
