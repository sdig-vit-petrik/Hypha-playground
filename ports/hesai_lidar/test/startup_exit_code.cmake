# Runs the node NODE with the parameter file of CASE and fails unless it exits with
# EXPECTED. cmake -P passes NODE, CASE, EXPECTED and WORK_DIR, and CONFIG (a valid
# parameter file of the node) for the cases that change it.
#
#   missing    a parameter file that does not exist
#   malformed  a parameter file that is not TOML
#   unsupported  source_type 3, the packets of a topic, which is not ported
#   badvalue   a handover_depth of 0, below its range
#   unread     a key that nothing reads
#   nopcap     a pcap file that does not exist: the SDK does not initialise, and the run fails (70)
#
# A configuration refused before the run is exit 78 (hypha::kExitConfiguration), which a
# supervisor never restarts; 70 would be restarted without end.

get_filename_component(node_name "${NODE}" NAME)
set(parameter_file "${WORK_DIR}/${node_name}_${CASE}.toml")
file(REMOVE "${parameter_file}")
if(CASE STREQUAL "malformed")
  file(WRITE "${parameter_file}" "handover_depth = \n[unterminated\n")
elseif(CASE STREQUAL "unsupported")
  file(READ "${CONFIG}" parameters)
  string(REPLACE "source_type = 2" "source_type = 3" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "badvalue")
  file(READ "${CONFIG}" parameters)
  string(REPLACE "handover_depth = 10" "handover_depth = 0" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "unread")
  file(READ "${CONFIG}" parameters)
  string(REPLACE "source_type = 2" "source_type = 2\ntypo_key = 1" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(CASE STREQUAL "nopcap")
  file(READ "${CONFIG}" parameters)
  string(REPLACE "\${HESAI_TEST_PCAP}" "${WORK_DIR}/no_such.pcap" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
elseif(NOT CASE STREQUAL "missing")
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
