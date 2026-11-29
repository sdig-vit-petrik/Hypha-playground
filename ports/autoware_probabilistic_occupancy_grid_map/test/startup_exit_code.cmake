# Runs the node NODE with the parameter file of CASE and fails unless it exits with EXPECTED.
# cmake -P passes NODE, CASE, EXPECTED, WORK_DIR and CONFIG (a valid parameter file of the node).
#
#   missing     map_length is not in the file: a required key
#   badvalue    map_resolution = 0.0: not positive
#   queue       max_queue_size = 4: above the depth of the policy of the clouds
#   text        map_length = "150.0": a text value where a number is read
#   projective  grid_map_type of the projective grid map, which this port does not take: refused
#   toolarge    a grid that does not fit grid_max_bytes
#   unread      a key that nothing reads
#   malformed   a file that is not TOML
#   nofile      a parameter file that does not exist
#   usage       two arguments: the usage line, exit 2 (the file is valid)
#   runs        the shipped file as it is: the node starts and is still running after 3 s (EXPECTED is the text CMake gives
#               for a process that was ended by the timeout), in a bus domain of its own

get_filename_component(node_name "${NODE}" NAME)
set(parameter_file "${WORK_DIR}/${node_name}_${CASE}.toml")
file(REMOVE "${parameter_file}")
if(CASE STREQUAL "missing")
  file(READ "${CONFIG}" parameters)
  string(REPLACE "map_length = 150.0" "" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "badvalue")
  file(READ "${CONFIG}" parameters)
  string(REPLACE "map_resolution = 0.5" "map_resolution = 0.0" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "queue")
  file(READ "${CONFIG}" parameters)
  string(REPLACE "max_queue_size = 3" "max_queue_size = 4" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "text")
  file(READ "${CONFIG}" parameters)
  string(REPLACE "map_length = 150.0" "map_length = \"150.0\"" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "unread")
  file(READ "${CONFIG}" parameters)
  string(REPLACE "map_length = 150.0" "map_length = 150.0\ntypo_key = 1" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "malformed")
  file(WRITE "${parameter_file}" "map_length = \n[unterminated\n")
elseif(CASE STREQUAL "projective")
  file(READ "${CONFIG}" parameters)
  string(REPLACE "OccupancyGridMapFixedBlindSpot\"" "OccupancyGridMapProjectiveBlindSpot\"" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "toolarge")
  file(READ "${CONFIG}" parameters)
  string(REPLACE "map_length = 150.0" "map_length = 15000.0" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "nofile")
  set(parameter_file "${WORK_DIR}/no_such_file.toml")
elseif(CASE STREQUAL "usage")
  file(READ "${CONFIG}" parameters)
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "runs")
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

set(timeout 30)
if(CASE STREQUAL "runs")
  set(timeout 3)
  # a domain name is at most 32 characters of [a-z0-9_]
  string(MD5 digest "${node_name}")
  string(SUBSTRING "${digest}" 0 12 digest)
  set(ENV{HYPHA_DOMAIN} "startup_${digest}")
endif()
execute_process(
  COMMAND "${NODE}" ${arguments}
  RESULT_VARIABLE exit_code
  OUTPUT_VARIABLE output
  ERROR_VARIABLE output
  TIMEOUT ${timeout}
)
file(REMOVE "${parameter_file}")
if(NOT exit_code STREQUAL "${EXPECTED}")
  message(FATAL_ERROR "${node_name} ${CASE}: exit code '${exit_code}', expected ${EXPECTED}\n${output}")
endif()
