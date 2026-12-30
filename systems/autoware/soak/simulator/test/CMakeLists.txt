# What the libraries of the ports link to, found again here: an imported target is known only in the directory that finds it.
find_package(Eigen3 REQUIRED NO_MODULE)
find_package(Boost REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)
find_package(yaml-cpp REQUIRED)
find_package(GTest REQUIRED)

set(SYSTEM "${CMAKE_CURRENT_SOURCE_DIR}/../../..")
foreach(name route terrain lidar soak_simulator soak_cameras stack)
  add_executable(soak_simulator_${name}_test test_${name}.cpp)
  target_link_libraries(soak_simulator_${name}_test PRIVATE soak_simulator_core GTest::gtest_main)
  target_compile_options(soak_simulator_${name}_test PRIVATE -Wall -Wextra -Wpedantic)
  target_compile_definitions(soak_simulator_${name}_test PRIVATE
    SOAK_SIMULATOR_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/../config"
    SOAK_SIMULATOR_TEST_DIR="${CMAKE_CURRENT_BINARY_DIR}"
    AUTOWARE_CONFIG="${SYSTEM}/config")
  hypha_add_test(soak_simulator_${name}_test)
  set_tests_properties(soak_simulator_${name}_test PROPERTIES LABELS autoware)
endforeach()
target_link_libraries(soak_simulator_soak_cameras_test PRIVATE soak_cameras_core)
target_link_libraries(soak_simulator_stack_test PRIVATE loader_core gnss_poser_node ground_filter_node)
