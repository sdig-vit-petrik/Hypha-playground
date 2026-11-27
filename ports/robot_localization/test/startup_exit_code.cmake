# Runs the node NODE with the parameter file of CASE and fails unless it exits with EXPECTED.
# cmake -P passes NODE, CASE, EXPECTED, WORK_DIR and CONFIG (the installed parameter file of the node).
#
#   missing       a parameter file that does not exist
#   malformed     a parameter file that is not TOML
#   notable       an input listed in odom_inputs that has no [ports.inputs.<name>] table
#   textnumber    the frequency written as text
#   smooth        smooth_lagged_data = true, which this port refuses
#   unreadkey     a key that nothing reads (print_diagnostics: diagnostics are not ported)
#   secondargument a second command line argument (exit 2)
#
# A configuration refused before the run is exit 78 (hypha::kExitConfiguration), which a supervisor
# never restarts; 70 would be restarted without end.

get_filename_component(node_name "${NODE}" NAME)
set(parameter_file "${WORK_DIR}/${node_name}_${CASE}.toml")
file(REMOVE "${parameter_file}")
file(READ "${CONFIG}" parameters)
set(arguments "${parameter_file}")
if(CASE STREQUAL "malformed")
  file(WRITE "${parameter_file}" "frequency = \n[unterminated\n")
elseif(CASE STREQUAL "notable")
  string(REPLACE "odom_inputs = [\"odom0\", \"odom1\"]" "odom_inputs = [\"odom0\", \"odom9\"]" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "textnumber")
  string(REPLACE "frequency = 30.0" "frequency = \"30\"" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "smooth")
  file(WRITE "${parameter_file}" "smooth_lagged_data = true\n${parameters}")
elseif(CASE STREQUAL "unreadkey")
  file(WRITE "${parameter_file}" "print_diagnostics = true\n${parameters}")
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
