# Runs the node NODE with the parameter file of CASE and fails unless it exits with EXPECTED.
# cmake -P passes NODE, CASE, EXPECTED, WORK_DIR and CONFIG (a valid parameter file of the node).
#
#   missing        map_projector_info_path is not in the file: a required key
#   badvalue       map_projector_info_path names a file that does not exist
#   notprojection  map_projector_info_path names a file that is no projection (projector_type Mercator)
#   text           map_projector_info_path = 1: a number where a text is read
#   unread         a key that nothing reads
#   malformed      a file that is not TOML
#   nofile         a parameter file that does not exist
#   usage          two arguments: the usage line, exit 2 (the file is valid)
#   runs           the file as it is: the node starts and is still running after 3 s (EXPECTED is the text CMake gives
#                  for a process that was ended by the timeout), in a bus domain of its own

get_filename_component(node_name "${NODE}" NAME)
set(parameter_file "${WORK_DIR}/${node_name}_${CASE}.toml")
file(REMOVE "${parameter_file}")
set(key_pattern "map_projector_info_path = \"[^\"]*\"")
if(CASE STREQUAL "missing")
  file(READ "${CONFIG}" parameters)
  string(REGEX REPLACE "${key_pattern}" "" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "badvalue")
  file(READ "${CONFIG}" parameters)
  string(REGEX REPLACE "${key_pattern}" "map_projector_info_path = \"${WORK_DIR}/no_such_projection.yaml\"" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "notprojection")
  file(WRITE "${WORK_DIR}/mercator.yaml" "projector_type: Mercator\n")
  file(READ "${CONFIG}" parameters)
  string(REGEX REPLACE "${key_pattern}" "map_projector_info_path = \"${WORK_DIR}/mercator.yaml\"" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "text")
  file(READ "${CONFIG}" parameters)
  string(REGEX REPLACE "${key_pattern}" "map_projector_info_path = 1" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "unread")
  file(READ "${CONFIG}" parameters)
  string(REPLACE "[node]" "typo_key = 1\n\n[node]" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "malformed")
  file(WRITE "${parameter_file}" "map_projector_info_path = \n[unterminated\n")
elseif(CASE STREQUAL "nofile")
  set(parameter_file "${WORK_DIR}/no_such_file.toml")
elseif(CASE STREQUAL "usage" OR CASE STREQUAL "runs")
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
