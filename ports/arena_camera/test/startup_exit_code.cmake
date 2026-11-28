# Runs the node NODE with the parameter file of CASE and fails unless it exits with EXPECTED.
# cmake -P passes NODE, CASE, EXPECTED and WORK_DIR, and CONFIG, a valid parameter file of the
# node, for the cases that change it.
#
#   missing          a parameter file that does not exist
#   malformed        a parameter file that is not TOML
#   unread           a key that nothing reads
#   nobound          no image_max_bytes
#   zerobound        an image_max_bytes of 0, below its range
#   badframerate     frame_rate = 0
#   badexposure      exposure = 0
#   badgain          gain = 2
#   badbinning       binning_x = 33
#   badencoding      an image_encoding with no pixel format
#   badtimeout       grab_timeout_ms = 0
#   badcalibration   a camera_info_url file whose camera matrix has 8 numbers
#   noserver         a file without its [ports.servers.set_exposure] table
#   noport           a file without its [ports.outputs.image_raw] table
#   secondargument   a second argument: exit 2
#
# A configuration refused before the run is exit 78 (hypha::kExitConfiguration), which a
# supervisor never restarts; 70 would be restarted without end.

get_filename_component(node_name "${NODE}" NAME)
set(parameter_file "${WORK_DIR}/${node_name}_${CASE}.toml")
file(REMOVE "${parameter_file}")
file(READ "${CONFIG}" parameters)

# A complete calibration file, but for a camera matrix of 8 numbers.
set(calibration_file "${WORK_DIR}/${node_name}_${CASE}_calibration.yaml")
file(WRITE "${calibration_file}" "image_width: 8\nimage_height: 8\ndistortion_model: plumb_bob\n")
file(APPEND "${calibration_file}" "camera_matrix:\n  rows: 3\n  cols: 3\n  data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 1.0]\n")
file(APPEND "${calibration_file}" "distortion_coefficients:\n  rows: 1\n  cols: 5\n  data: [0.0, 0.0, 0.0, 0.0, 0.0]\n")
file(APPEND "${calibration_file}" "rectification_matrix:\n  rows: 3\n  cols: 3\n  data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]\n")
file(APPEND "${calibration_file}" "projection_matrix:\n  rows: 3\n  cols: 4\n  data: [1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0]\n")

set(extra "")
set(arguments "${parameter_file}")
if(CASE STREQUAL "missing")
  file(REMOVE "${parameter_file}")
elseif(CASE STREQUAL "malformed")
  file(WRITE "${parameter_file}" "image_max_bytes = \n[unterminated\n")
elseif(CASE STREQUAL "unread")
  set(extra "typo_key = 1\n")
elseif(CASE STREQUAL "nobound")
  string(REGEX REPLACE "image_max_bytes = [0-9]+\n" "" parameters "${parameters}")
elseif(CASE STREQUAL "zerobound")
  string(REGEX REPLACE "image_max_bytes = [0-9]+" "image_max_bytes = 0" parameters "${parameters}")
elseif(CASE STREQUAL "badframerate")
  set(extra "frame_rate = 0.0\n")
elseif(CASE STREQUAL "badexposure")
  set(extra "exposure = 0.0\n")
elseif(CASE STREQUAL "badgain")
  set(extra "gain = 2.0\n")
elseif(CASE STREQUAL "badbinning")
  set(extra "binning_x = 33\n")
elseif(CASE STREQUAL "badencoding")
  set(extra "image_encoding = \"rgba8\"\n")
elseif(CASE STREQUAL "badtimeout")
  set(extra "grab_timeout_ms = 0\n")
elseif(CASE STREQUAL "badcalibration")
  set(extra "camera_info_url = \"${calibration_file}\"\n")

elseif(CASE STREQUAL "noserver")
  string(REPLACE "[ports.servers.set_exposure]\nservice = \"~/set_exposure\"\n" "" parameters "${parameters}")
elseif(CASE STREQUAL "noport")
  string(REPLACE "[ports.outputs.image_raw]\ntopic = \"~/image_raw\"\n" "" parameters "${parameters}")
elseif(CASE STREQUAL "secondargument")
  set(arguments "${parameter_file}" "${parameter_file}")
else()
  message(FATAL_ERROR "unknown case '${CASE}'")
endif()
if(NOT CASE STREQUAL "missing" AND NOT CASE STREQUAL "malformed")
  string(REPLACE "# CASE_KEYS\n" "${extra}" parameters "${parameters}")
  file(WRITE "${parameter_file}" "${parameters}")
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
