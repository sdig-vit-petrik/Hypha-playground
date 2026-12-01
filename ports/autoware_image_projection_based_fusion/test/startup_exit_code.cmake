# Runs the node NODE with the parameter file of CASE and fails unless it exits with EXPECTED.
# cmake -P passes NODE, CASE, EXPECTED, WORK_DIR and CONFIG (a valid parameter file of the node, its paths absolute).
#
#   missing     fusion_distance is not in the file: a required key
#   range       fusion_distance = -1.0: not positive
#   queue       max_queue_size = 4: above the depth of the policy (3)
#   bound       output_max_bytes = 0: below its range
#   text        fusion_distance = "100.0": a text value where a number is read
#   unread      a key that nothing reads
#   cameras     three names of cameras and two offsets: the arrays do not agree
#   malformed   a file that is not TOML
#   nofile      a parameter file that does not exist
#   usage       two arguments: the usage line, exit 2 (the file is valid)
#   runs        the file as it is: the node starts and is still running after 3 s (EXPECTED is the text CMake gives for a process
#               that was ended by the timeout), in a bus domain of its own

get_filename_component(node_name "${NODE}" NAME)
set(parameter_file "${WORK_DIR}/${node_name}_${CASE}.toml")
file(REMOVE "${parameter_file}")
function(edit_config from to)
  file(READ "${CONFIG}" parameters)
  string(REPLACE "${from}" "${to}" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
endfunction()
if(CASE STREQUAL "missing")
  edit_config("fusion_distance = 100.0\nstrict" "strict")
elseif(CASE STREQUAL "range")
  edit_config("fusion_distance = 100.0\nstrict" "fusion_distance = -1.0\nstrict")
elseif(CASE STREQUAL "queue")
  edit_config("max_queue_size = 3" "max_queue_size = 4")
elseif(CASE STREQUAL "bound")
  edit_config("output_max_bytes = 8000000" "output_max_bytes = 0")
elseif(CASE STREQUAL "text")
  edit_config("fusion_distance = 100.0\nstrict" "fusion_distance = \"100.0\"\nstrict")
elseif(CASE STREQUAL "unread")
  edit_config("max_queue_size = 3" "max_queue_size = 3\ntypo_key = 1")
elseif(CASE STREQUAL "cameras")
  edit_config("rois_timestamp_offsets = [0.0, 0.0, 0.0]" "rois_timestamp_offsets = [0.0, 0.0]")
elseif(CASE STREQUAL "malformed")
  file(WRITE "${parameter_file}" "fusion_distance = \n[unterminated\n")
elseif(CASE STREQUAL "nofile")
  set(parameter_file "${WORK_DIR}/no_such_file.toml")
elseif(CASE STREQUAL "usage" OR CASE STREQUAL "runs")
  edit_config("" "")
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
