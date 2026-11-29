# Runs the node NODE with the parameter file of CASE and fails unless it exits with EXPECTED.
# cmake -P passes NODE, CASE, EXPECTED, WORK_DIR and CONFIG (a valid parameter file of the node).
#
#   missing     tolerance_m is not in the file: a required key
#   badvalue    tolerance_m = 0.0: not positive
#   queue       max_queue_size = 4: above the depth of the policy of the clouds
#   text        tolerance_m = "0.7": a text value where a number is read
#   unread      a key that nothing reads
#   malformed   a file that is not TOML
#   nofile      a parameter file that does not exist
#   usage       two arguments: the usage line, exit 2 (the file is valid)

get_filename_component(node_name "${NODE}" NAME)
set(parameter_file "${WORK_DIR}/${node_name}_${CASE}.toml")
file(REMOVE "${parameter_file}")
if(CASE STREQUAL "missing")
  file(READ "${CONFIG}" parameters)
  string(REPLACE "tolerance_m = 0.7" "" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "badvalue")
  file(READ "${CONFIG}" parameters)
  string(REPLACE "tolerance_m = 0.7" "tolerance_m = 0.0" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "queue")
  file(READ "${CONFIG}" parameters)
  string(REPLACE "max_queue_size = 3" "max_queue_size = 4" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "text")
  file(READ "${CONFIG}" parameters)
  string(REPLACE "tolerance_m = 0.7" "tolerance_m = \"0.7\"" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "unread")
  file(READ "${CONFIG}" parameters)
  string(REPLACE "tolerance_m = 0.7" "tolerance_m = 0.7\ntypo_key = 1" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "malformed")
  file(WRITE "${parameter_file}" "tolerance_m = \n[unterminated\n")
elseif(CASE STREQUAL "nofile")
  set(parameter_file "${WORK_DIR}/no_such_file.toml")
elseif(CASE STREQUAL "usage")
  file(READ "${CONFIG}" parameters)
  file(WRITE "${parameter_file}" "${parameters}")
else()
  message(FATAL_ERROR "unknown case '${CASE}'")
endif()

if(CASE STREQUAL "usage")
  set(arguments "${parameter_file}" "extra_argument")
else()
  set(arguments "${parameter_file}")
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
