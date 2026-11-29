# Runs the node NODE with the parameter file of CASE and fails unless it exits with EXPECTED.
# cmake -P passes NODE, CASE, EXPECTED, WORK_DIR and CONFIG (a valid parameter file of the node, its paths absolute).
#
#   missing     score_threshold is not in the file: a required key
#   range       score_threshold = 1.5: above its range
#   queue       max_queue_size = 3: above the depth of the image policy (2)
#   bound       output_max_bytes = 0: below its range
#   text        input_width = "416": a text value where a number is read
#   unread      a key that nothing reads
#   nomodel     a model_path that is no file
#   nolabel     a label_path that is no file
#   malformed   a file that is not TOML
#   nofile      a parameter file that does not exist
#   usage       two arguments: the usage line, exit 2 (the file is valid)
#   runs        the file as it is: the node starts and is still running after 5 s (EXPECTED is the text CMake gives for a process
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
  edit_config("score_threshold = 0.35" "")
elseif(CASE STREQUAL "range")
  edit_config("score_threshold = 0.35" "score_threshold = 1.5")
elseif(CASE STREQUAL "queue")
  edit_config("max_queue_size = 2" "max_queue_size = 3")
elseif(CASE STREQUAL "bound")
  edit_config("output_max_bytes = 1000000" "output_max_bytes = 0")
elseif(CASE STREQUAL "text")
  edit_config("input_width = 416" "input_width = \"416\"")
elseif(CASE STREQUAL "unread")
  edit_config("max_queue_size = 2" "max_queue_size = 2\ntypo_key = 1")
elseif(CASE STREQUAL "nomodel")
  edit_config("yolox_tiny.onnx" "no_such_model.onnx")
elseif(CASE STREQUAL "nolabel")
  edit_config("coco_label.txt" "no_such_label.txt")
elseif(CASE STREQUAL "malformed")
  file(WRITE "${parameter_file}" "score_threshold = \n[unterminated\n")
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
  set(timeout 5)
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
