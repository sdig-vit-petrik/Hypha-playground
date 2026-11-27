# The Arena SDK as the target `arena_sdk`: the real one from ARENA_SDK_ROOT, else the test double
# of test/fake_arena, which stands behind the same include paths.
#
#   cmake -S ports/arena_camera -B build/arena_camera -DARENA_SDK_ROOT=/opt/ArenaSDK/ArenaSDK_Linux_x64
#
# The real branch is cmake/Findarena_sdk.cmake of arena_camera_ros v1.5, for a root that the
# caller names in place of /etc/ld.so.conf.d/Arena_SDK.conf. It has never run: the SDK is
# proprietary and was not available to the port.

if(ARENA_SDK_ROOT)
  # The layouts of the SDK that upstream knows: two generations of GenICam on x86-64, and ARM.
  set(_arena_genicam_layouts
    "Linux64_x64:gcc421_v3_0:lib64"
    "Linux64_x64:gcc54_v3_3_LUCID:lib64"
    "Linux64_ARM:gcc54_v3_3_LUCID:lib")
  foreach(_layout IN LISTS _arena_genicam_layouts)
    string(REPLACE ":" ";" _layout "${_layout}")
    list(GET _layout 0 _dir)
    list(GET _layout 1 _suffix)
    list(GET _layout 2 _arena_lib)
    set(_genicam "${ARENA_SDK_ROOT}/GenICam/library/lib/${_dir}")
    if(EXISTS "${_genicam}/libGCBase_${_suffix}.so")
      break()
    endif()
    unset(_dir)
  endforeach()
  if(NOT _dir)
    message(FATAL_ERROR "LUCID GenICam not found in ARENA_SDK_ROOT=${ARENA_SDK_ROOT}")
  endif()

  add_library(arena_sdk INTERFACE)
  target_include_directories(arena_sdk SYSTEM INTERFACE
    "${ARENA_SDK_ROOT}/GenICam/library/CPP/include" "${ARENA_SDK_ROOT}/include/Arena")
  target_link_libraries(arena_sdk INTERFACE
    "${ARENA_SDK_ROOT}/${_arena_lib}/libarena.so"
    "${ARENA_SDK_ROOT}/${_arena_lib}/libsave.so"
    "${ARENA_SDK_ROOT}/${_arena_lib}/libgentl.so"
    "${_genicam}/libGCBase_${_suffix}.so"
    "${_genicam}/libGenApi_${_suffix}.so")
  message(STATUS "arena_camera: the Arena SDK of ${ARENA_SDK_ROOT} (${_dir})")
else()
  add_library(arena_sdk STATIC test/fake_arena/fake_arena.cpp)
  target_include_directories(arena_sdk PUBLIC test/fake_arena)
  target_compile_features(arena_sdk PUBLIC cxx_std_23)
  message(STATUS "arena_camera: no ARENA_SDK_ROOT, built against the test double of test/fake_arena")
endif()
