# The tests of the port. They run against the test double of the Arena API, so this file is
# included only for a build without ARENA_SDK_ROOT. A ctest entry runs in a bus domain of its own.

find_package(GTest REQUIRED)
enable_testing()

set(ARENA_TEST_DIR "${CMAKE_CURRENT_LIST_DIR}")
set(ARENA_TEST_WORK_DIR "${CMAKE_BINARY_DIR}/test_work")
file(MAKE_DIRECTORY "${ARENA_TEST_WORK_DIR}")

# One executable of gtest cases, linked with the driver and the double; every case in its own
# ctest entry when it needs a process of its own (a process reads one parameter file), else all
# cases in one entry.
function(arena_add_test name source)
  cmake_parse_arguments(ARG "" "" "CASES;DEFINITIONS" ${ARGN})
  add_executable(${name} ${ARENA_TEST_DIR}/${source})
  target_include_directories(${name} PRIVATE ${ARENA_TEST_DIR} ${ARENA_TEST_DIR}/fake_arena)
  target_link_libraries(${name} PRIVATE arena_camera_lib GTest::gtest_main)
  target_compile_options(${name} PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(${name} PRIVATE ARENA_TEST_WORK_DIR="${ARENA_TEST_WORK_DIR}" ${ARG_DEFINITIONS})
  if(ARG_CASES)
    foreach(case IN LISTS ARG_CASES)
      hypha_add_test(${name}_${case} COMMAND ${name} --gtest_filter=*.${case})
      set_tests_properties(${name}_${case} PROPERTIES TIMEOUT 120)
    endforeach()
  else()
    hypha_add_test(${name})
    set_tests_properties(${name} PROPERTIES TIMEOUT 120)
  endif()
endfunction()

arena_add_test(arena_camera_encoding_test test_encoding_conversions.cpp)
arena_add_test(arena_camera_parameter_test test_parameters.cpp)
arena_add_test(arena_camera_device_test test_arena_device.cpp)

arena_add_test(arena_camera_node_test test_node.cpp CASES
  ImageAndCameraInfoArriveWithEqualStamps
  TheRateIsTheFrameRate
  NothingIsGrabbedWhileNobodyListens
  TheCalibrationIsTheCameraInfo
  ACameraThatSendsNothingForAWhileIsWaitedForAndThenServed
  ARemovedCameraComesBack
  TheNodeStopsPromptlyWhileTheCameraSendsNothing
  TheNodeStopsPromptlyWhileItWaitsForACamera
  ACameraThatAppearsAfterTheStartIsServed)

arena_add_test(arena_camera_services_test test_node_services.cpp
  DEFINITIONS ARENA_HYPHA_TOOL="$<TARGET_FILE:hypha::hypha>"
    ARENA_INSTALLED_CONFIG="${CMAKE_CURRENT_LIST_DIR}/../config/arena_camera.toml"
  CASES
  TheSettersAreAnsweredByTheWorkerWhileItGrabs
  ATargetOutOfRangeIsMovedToTheLimit
  TheBinningOfAStreamingCameraStaysAndTheAnswerSaysSo
  SetRoiIsTheStubOfUpstream
  SleepingStopsTheGrabbingAndAwakeningStartsIt
  ABrightnessThatTheImageHasIsReachedAtOnce
  ABrightnessThatCannotBeReachedIsFalse
  TheCameraInfoThatIsSetIsPublishedAndStored
  WithoutACameraInfoUrlTheCameraInfoIsTakenAndNotStored
  ACameraThatIsNotThereRefusesTheSetters
  ARemovedCameraRefusesTheSettersAndAnswersThemAgainWhenItComesBack
  TheInstalledParameterFileServesEverySetter
  TheOperatorCallsTheSettersFromTheShell
  TheOperatorIsRefusedWhileTheCameraIsNotThere)

arena_add_test(arena_camera_bus_test test_node_process.cpp
  DEFINITIONS ARENA_NODE="$<TARGET_FILE:arena_camera_node>"
  CASES
  ASubscriberReceivesImageAndCameraInfoWithEqualStamps
  InterruptEndsTheNodeWhileTheCameraSendsNothing
  ACameraThatIsNotThereIsWaitedForAndInterruptEndsTheWait
  AnImageAboveTheBoundStopsTheNodeAsFailed)
add_dependencies(arena_camera_bus_test arena_camera_node)

# A node refuses a configuration it cannot run: exit 78, never restarted. The cases of
# test/startup_exit_code.cmake change test/node.toml.
foreach(case IN ITEMS missing malformed unread nobound zerobound badframerate badexposure badgain badbinning
    badencoding badtimeout badcalibration noserver noport)
  hypha_add_test(arena_camera_node_startup_${case} COMMAND ${CMAKE_COMMAND}
    -DNODE=$<TARGET_FILE:arena_camera_node>
    -DCASE=${case}
    -DEXPECTED=78
    -DWORK_DIR=${ARENA_TEST_WORK_DIR}
    -DCONFIG=${ARENA_TEST_DIR}/node.toml
    -P ${ARENA_TEST_DIR}/startup_exit_code.cmake)
endforeach()
hypha_add_test(arena_camera_node_startup_secondargument COMMAND ${CMAKE_COMMAND}
  -DNODE=$<TARGET_FILE:arena_camera_node>
  -DCASE=secondargument
  -DEXPECTED=2
  -DWORK_DIR=${ARENA_TEST_WORK_DIR}
  -DCONFIG=${ARENA_TEST_DIR}/node.toml
  -P ${ARENA_TEST_DIR}/startup_exit_code.cmake)

# Measuring tools, run by test/performance.sh; not tests.
add_executable(arena_camera_probe ${ARENA_TEST_DIR}/frame_probe.cpp)
target_include_directories(arena_camera_probe PRIVATE ${ARENA_TEST_DIR}/fake_arena)
target_link_libraries(arena_camera_probe PRIVATE arena_camera_lib)
add_executable(arena_camera_publish_bench ${ARENA_TEST_DIR}/publish_bench.cpp)
target_link_libraries(arena_camera_publish_bench PRIVATE arena_camera_lib)
