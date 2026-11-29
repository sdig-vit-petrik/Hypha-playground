# Runs the node NODE with the parameter file of CASE and fails unless it exits with EXPECTED.
# cmake -P passes NODE, CASE, EXPECTED, WORK_DIR and CONFIG (a valid parameter file of the node).
#
#   missing     publish_rate is not in the file: a required key
#   badvalue    publish_rate = 0.0: not positive
#   tracker     a tracker type that does not exist, in tracker_assignment
#   profile     the profile of a tracker that tracker_assignment matches is not in the file
#   nochannel   no [[input_channels]]: no input
#   odometry    ego_source = "odometry" without the topic of the odometry input
#   merged      publish_merged_objects = true without the topic of the output
#   text        publish_rate = "10": a text value where a number is read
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
  string(REPLACE "publish_rate = 10.0" "" parameters "${parameters}")
elseif(CASE STREQUAL "badvalue")
  string(REPLACE "publish_rate = 10.0" "publish_rate = 0.0" parameters "${parameters}")
elseif(CASE STREQUAL "tracker")
  string(REPLACE "create = \"static_tracker\"" "create = \"no_such_tracker\"" parameters "${parameters}")
elseif(CASE STREQUAL "profile")
  string(REPLACE "[tracker_profiles.static_tracker.bounding_box.hazard]" "[tracker_profiles.static_tracker.bounding_box.unknown]" parameters "${parameters}")
elseif(CASE STREQUAL "nochannel")
  string(REPLACE "[[input_channels]]" "[input_channel_typo]" parameters "${parameters}")
elseif(CASE STREQUAL "odometry")
  string(REPLACE "ego_source = \"tf\"" "ego_source = \"odometry\"" parameters "${parameters}")
elseif(CASE STREQUAL "merged")
  string(REPLACE "publish_merged_objects = false" "publish_merged_objects = true" parameters "${parameters}")
elseif(CASE STREQUAL "text")
  string(REPLACE "publish_rate = 10.0" "publish_rate = \"10\"" parameters "${parameters}")
elseif(CASE STREQUAL "unread")
  string(REPLACE "publish_rate = 10.0" "publish_rate = 10.0\ntypo_key = 1" parameters "${parameters}")
elseif(CASE STREQUAL "malformed")
  set(parameters "publish_rate = \n[unterminated\n")
elseif(CASE STREQUAL "nofile")
  set(parameters "")
elseif(CASE STREQUAL "usage" OR CASE STREQUAL "runs")
  # the shipped file as it is
else()
  message(FATAL_ERROR "unknown case '${CASE}'")
endif()
if(CASE STREQUAL "nofile")
  set(parameter_file "${WORK_DIR}/no_such_file.toml")
else()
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
