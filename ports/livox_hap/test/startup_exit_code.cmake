# Runs the node NODE with the parameter file of CASE and fails unless it exits with EXPECTED.
# cmake -P passes NODE, CASE, EXPECTED, WORK_DIR and CONFIG (a valid parameter file of the node).
#
#   missing       a parameter file that does not exist
#   malformed     a parameter file that is not TOML
#   badvalue      a publish_freq of 0, below its range
#   unread        a key that nothing reads
#   noip          a lidar address that is no address
#   nooutput      no topic for any cloud
#   nohost        a host address that is no address of this machine: the SDK cannot bind it
#
# A configuration refused before the run is exit 78 (hypha::kExitConfiguration), which a
# supervisor never restarts.

get_filename_component(node_name "${NODE}" NAME)
set(parameter_file "${WORK_DIR}/${node_name}_${CASE}.toml")
file(REMOVE "${parameter_file}")
set(ENV{LIVOX_TEST_HOST_IP} "127.0.0.1")
file(READ "${CONFIG}" parameters)
if(CASE STREQUAL "malformed")
  file(WRITE "${parameter_file}" "handover_depth = \n[unterminated\n")
elseif(CASE STREQUAL "badvalue")
  string(REPLACE "publish_freq = 10.0" "publish_freq = 0.0" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "unread")
  string(REPLACE "publish_freq = 10.0" "publish_freq = 10.0\ntypo_key = 1" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "noip")
  string(REPLACE "ip = \"127.0.0.2\"" "ip = \"lidar.local\"" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "nooutput")
  string(REPLACE "[ports.outputs.points]\ntopic = \"/livox/lidar\"" "[ports.outputs.points]\ntopic = \"\"" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "nohost")
  set(ENV{LIVOX_TEST_HOST_IP} "192.0.2.77")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "missing")
  # the file is not written
else()
  message(FATAL_ERROR "unknown case '${CASE}'")
endif()

execute_process(
  COMMAND "${NODE}" "${parameter_file}"
  RESULT_VARIABLE exit_code
  OUTPUT_VARIABLE output
  ERROR_VARIABLE output
  TIMEOUT 30
)
file(REMOVE "${parameter_file}")
if(NOT exit_code STREQUAL "${EXPECTED}")
  message(FATAL_ERROR "${node_name} ${CASE}: exit code '${exit_code}', expected ${EXPECTED}\n${output}")
endif()
