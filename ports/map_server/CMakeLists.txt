# map_server: a hypha port of ros-planning/navigation map_server (noetic-devel, package
# version 1.17.3). The node loads a map (yaml + image) named by the TOML key map_file and
# publishes it latched on /map and /map_metadata; static_map and change_map are
# services. Built against an installed Hypha SDK:
#
#   cmake -S ports/map_server -B build/map_server -DCMAKE_PREFIX_PATH=<prefix>
#   cmake --build build/map_server && ctest --test-dir build/map_server

cmake_minimum_required(VERSION 3.20)
project(map_server VERSION 1.17.3 LANGUAGES CXX)

include(GNUInstallDirs)

find_package(hypha CONFIG REQUIRED)
find_package(GTest REQUIRED)
find_package(Bullet REQUIRED)
find_package(Boost REQUIRED COMPONENTS filesystem)
find_package(yaml-cpp 0.6 REQUIRED)
find_package(SDL REQUIRED)
find_package(SDL_image REQUIRED)

# The message types of the two services. nav_msgs/GetMap and nav_msgs/LoadMap are not in
# the SDK, and nav_msgs is a standard package that cannot be declared again.
hypha_generate_messages(
  PACKAGE map_server_msgs
  SRV_DIR "${CMAKE_CURRENT_SOURCE_DIR}/srv"
  DEPENDS nav_msgs)

add_library(map_server_image_loader src/image_loader.cpp)
target_include_directories(map_server_image_loader PUBLIC include)
target_include_directories(map_server_image_loader SYSTEM PRIVATE
  ${BULLET_INCLUDE_DIRS} ${SDL_INCLUDE_DIR} ${SDL_IMAGE_INCLUDE_DIRS})
target_link_libraries(map_server_image_loader PUBLIC
  hypha::sdk map_server_msgs ${BULLET_LIBRARIES} ${SDL_LIBRARY} ${SDL_IMAGE_LIBRARIES})
target_compile_features(map_server_image_loader PRIVATE cxx_std_23)

add_executable(map_server src/main.cpp)
target_link_libraries(map_server PRIVATE
  map_server_image_loader hypha::sdk map_server_msgs yaml-cpp::yaml-cpp Boost::filesystem)
target_compile_definitions(map_server PRIVATE HAVE_YAMLCPP_GT_0_5_0)
target_compile_features(map_server PRIVATE cxx_std_23)
target_compile_options(map_server PRIVATE -Wall -Wextra -Wpedantic)

# The SDK is a shared library, so an installed binary has to find it.
if(TARGET hypha::ffi)
  get_target_property(HYPHA_FFI_LIBRARY hypha::ffi IMPORTED_LOCATION)
  if(HYPHA_FFI_LIBRARY)
    get_filename_component(HYPHA_FFI_LIBRARY_DIR "${HYPHA_FFI_LIBRARY}" DIRECTORY)
    set_target_properties(map_server PROPERTIES INSTALL_RPATH "${HYPHA_FFI_LIBRARY_DIR}")
  endif()
endif()

install(TARGETS map_server RUNTIME DESTINATION "${CMAKE_INSTALL_BINDIR}")
install(DIRECTORY config/ DESTINATION "${CMAKE_INSTALL_DATADIR}/hypha-ports/map_server")

# copy test data to the directory the tests run in
function(copy_test_data)
  cmake_parse_arguments(PROJECT "" "" "FILES" ${ARGN})
  foreach(datafile ${PROJECT_FILES})
    file(COPY ${datafile} DESTINATION ${PROJECT_BINARY_DIR}/test)
  endforeach()
endfunction()

enable_testing()

copy_test_data(FILES
    test/testmap.bmp
    test/testmap.png
    test/testmap.yaml
    test/testmap2.png
    test/testmap2.yaml
    test/spectrum.png)

# gtest tests of the image loader (upstream test/utest.cpp, unchanged apart from the type
# name of the output).
add_executable(map_server_utest test/utest.cpp test/test_constants.cpp)
target_link_libraries(map_server_utest PRIVATE map_server_image_loader GTest::gtest)
target_compile_features(map_server_utest PRIVATE cxx_std_23)
hypha_add_test(map_server_utest)

# The re-expression of upstream test/rtest.cpp: the node runs in the test process and the
# test talks to it over the bus.
add_executable(map_server_rtest test/rtest_map_server.cpp test/test_constants.cpp)
target_link_libraries(map_server_rtest PRIVATE
  map_server_image_loader hypha::sdk map_server_msgs yaml-cpp::yaml-cpp Boost::filesystem GTest::gtest_main)
target_compile_features(map_server_rtest PRIVATE cxx_std_23)
target_compile_definitions(map_server_rtest PRIVATE HAVE_YAMLCPP_GT_0_5_0
  MAP_SERVER_TEST_CONFIG="${CMAKE_CURRENT_SOURCE_DIR}/test/map_server_test.toml"
  MAP_SERVER_TEST_DIR="${CMAKE_CURRENT_BINARY_DIR}/test"
  MAP_SERVER_HYPHA_TOOL="$<TARGET_FILE:hypha::hypha>")
hypha_add_test(map_server_rtest)
