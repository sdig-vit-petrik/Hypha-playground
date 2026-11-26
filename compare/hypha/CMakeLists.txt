# The Hypha probe of a comparison, built against an installed SDK.
#
#   cmake -S compare/hypha -B <build> -DCMAKE_PREFIX_PATH=<prefix> -DPROBE_SOURCE=<hypha_probe.cpp>
cmake_minimum_required(VERSION 3.20)
project(compare_probe LANGUAGES CXX)

find_package(hypha CONFIG REQUIRED)

add_executable(hypha_probe "${PROBE_SOURCE}")
target_link_libraries(hypha_probe PRIVATE hypha::sdk)
target_compile_features(hypha_probe PRIVATE cxx_std_23)
target_compile_options(hypha_probe PRIVATE -Wall -Wextra -Wpedantic)

# The SDK is a shared library, so the binary has to find it.
get_target_property(HYPHA_FFI_LIBRARY hypha::ffi IMPORTED_LOCATION)
get_filename_component(HYPHA_FFI_LIBRARY_DIR "${HYPHA_FFI_LIBRARY}" DIRECTORY)
set_target_properties(hypha_probe PROPERTIES BUILD_RPATH "${HYPHA_FFI_LIBRARY_DIR}")
