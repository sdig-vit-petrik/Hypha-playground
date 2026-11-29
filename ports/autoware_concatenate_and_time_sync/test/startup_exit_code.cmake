# Runs the node NODE with the parameter file of CASE and fails unless it exits with EXPECTED.
# cmake -P passes NODE, CASE, EXPECTED, WORK_DIR and CONFIG (a valid parameter file of the node).
#
#   missing     output_frame is not in the file: a required key
#   badvalue    timeout_sec = -1: not positive
#   queue       max_queue_size = 4: above the depth of the cloud policy (3)
#   bound       cloud_max_bytes = 0: below its range
#   text        is_motion_compensated = "true": a text value where a boolean is read
#   onecloud    input_names with one name: there is nothing to concatenate
#   twisttype   input_twist_topic_type is neither twist nor odom
#   strategy    matching_strategy.type is neither naive nor advanced
#   unread      a key that nothing reads
#   malformed   a file that is not TOML
#   nofile      a parameter file that does not exist
#   usage       two arguments: the usage line, exit 2 (the file is valid)
#   runs        the shipped file as it is: the node starts and is still running after 3 s (EXPECTED is the text CMake gives
#               for a process that was ended by the timeout), in a bus domain of its own

get_filename_component(node_name "${NODE}" NAME)
set(parameter_file "${WORK_DIR}/${node_name}_${CASE}.toml")
file(REMOVE "${parameter_file}")
file(READ "${CONFIG}" parameters)
if(CASE STREQUAL "missing")
  string(REPLACE "output_frame = \"base_link\"" "" parameters "${parameters}")
elseif(CASE STREQUAL "badvalue")
  string(REPLACE "timeout_sec = 0.2 " "timeout_sec = -1 " parameters "${parameters}")
elseif(CASE STREQUAL "queue")
  string(REPLACE "max_queue_size = 3" "max_queue_size = 4" parameters "${parameters}")
elseif(CASE STREQUAL "bound")
  string(REPLACE "cloud_max_bytes = 4000000" "cloud_max_bytes = 0" parameters "${parameters}")
elseif(CASE STREQUAL "text")
  string(REPLACE "is_motion_compensated = true" "is_motion_compensated = \"true\"" parameters "${parameters}")
elseif(CASE STREQUAL "onecloud")
  string(REPLACE "input_names = [\"right\", \"top\", \"left\"]" "input_names = [\"top\"]" parameters "${parameters}")
elseif(CASE STREQUAL "twisttype")
  string(REPLACE "input_twist_topic_type = \"twist\"" "input_twist_topic_type = \"velocity\"" parameters "${parameters}")
elseif(CASE STREQUAL "strategy")
  string(REPLACE "type = \"naive\"" "type = \"closest\"" parameters "${parameters}")
elseif(CASE STREQUAL "unread")
  string(REPLACE "max_queue_size = 3" "max_queue_size = 3\ntypo_key = 1" parameters "${parameters}")
elseif(CASE STREQUAL "malformed")
  set(parameters "timeout_sec = \n[unterminated\n")
elseif(CASE STREQUAL "nofile")
  set(parameter_file "${WORK_DIR}/no_such_file.toml")
elseif(CASE STREQUAL "usage" OR CASE STREQUAL "runs")
  # the file as it is
else()
  message(FATAL_ERROR "unknown case '${CASE}'")
endif()
if(NOT CASE STREQUAL "nofile")
  file(WRITE "${parameter_file}" "${parameters}")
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
