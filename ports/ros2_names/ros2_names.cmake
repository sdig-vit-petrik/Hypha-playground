# The ROS 2 names of the SDK's messages, for the ROS 2 cores the ports carry unchanged.
#
#   include("${CMAKE_CURRENT_SOURCE_DIR}/../ros2_names/ros2_names.cmake")
#   ros2_names(<target> PACKAGES <package>...)
#   target_link_libraries(<core> PUBLIC <target>)
#
# For each message <package>/<Name> it writes <package>/msg/<name>.hpp (rosidl's stem: PointCloud2 -> point_cloud2), and for each
# service <package>/srv/<name>.hpp, which include the SDK's <package/Name.h> and name the same types as package::msg::Name and
# package::srv::Name (with Name_Request and Name_Response). builtin_interfaces::msg::Time and Duration are the SDK's time and duration.
# The fields keep their ROS 1 names (stamp.secs, nsecs): a core that reads them is edited, as each port's UPSTREAM.md says.
#
# With sensor_msgs, <target> links hypha_companions (ports/hypha_companions), whose .h the sensor_msgs helpers' .hpp include.
#
# The SDK generated these until 0.4.0 (hypha_generate_ros2_headers, removed with the ROS 2 names, Hypha #329 and #417); the headers are
# the same. A package is the SDK's (std_msgs, sensor_msgs, ...) or one that hypha_generate_messages declared before this call.

function(_ros2_names_stem name out_var)
  string(REGEX REPLACE "(.)([A-Z][a-z]+)" "\\1_\\2" stem "${name}")
  string(REGEX REPLACE "([a-z0-9])([A-Z])" "\\1_\\2" stem "${stem}")
  string(TOLOWER "${stem}" stem)
  set(${out_var} "${stem}" PARENT_SCOPE)
endfunction()

# The definition file of <package>/<name>, or empty.
function(_ros2_names_find package name out_var)
  get_property(dirs GLOBAL PROPERTY HYPHA_STANDARD_DIR_${package})
  if(NOT dirs)
    get_property(dirs GLOBAL PROPERTY HYPHA_DECLARED_DIRS_${package})
  endif()
  set(found "")
  foreach(dir IN LISTS dirs)
    file(GLOB_RECURSE found "${dir}/${name}.msg")
    if(found)
      list(GET found 0 found)
      break()
    endif()
  endforeach()
  set(${out_var} "${found}" PARENT_SCOPE)
endfunction()

# The packages that the types of a definition reach, through their fields, transitively (Header is std_msgs/Header, as the generator
# reads it): their headers come with the definition's, and their ROS 2 namespaces are named with it.
function(_ros2_names_reach definition own out_var)
  set(reached "${own}")
  # pending entries are <package>|<file>: an unqualified type is one of the package of its file
  set(pending "${own}|${definition}")
  set(seen "")
  while(pending)
    list(POP_FRONT pending entry)
    if(entry IN_LIST seen)
      continue()
    endif()
    list(APPEND seen "${entry}")
    string(REPLACE "|" ";" parts "${entry}")
    list(GET parts 0 file_package)
    list(GET parts 1 file)
    file(STRINGS "${file}" lines REGEX "^[ \t]*[A-Za-z]")
    foreach(line IN LISTS lines)
      if(line MATCHES "^[ \t]*([A-Za-z_][A-Za-z0-9_]*)/([A-Za-z][A-Za-z0-9_]*)")
        set(package "${CMAKE_MATCH_1}")
        set(name "${CMAKE_MATCH_2}")
      elseif(line MATCHES "^[ \t]*Header[ \t\[]")
        set(package std_msgs)
        set(name Header)
      elseif(line MATCHES "^[ \t]*([A-Z][A-Za-z0-9_]*)[ \t\[]")
        # a type of the file's own package (constants and builtins are lower case)
        set(package "${file_package}")
        set(name "${CMAKE_MATCH_1}")
      else()
        continue()
      endif()
      if(package STREQUAL "builtin_interfaces")
        continue()   # time and duration of the SDK: the time aliases below
      endif()
      list(APPEND reached "${package}")
      _ros2_names_find("${package}" "${name}" dependency)
      if(dependency)
        list(APPEND pending "${package}|${dependency}")
      endif()
    endforeach()
  endwhile()
  list(REMOVE_DUPLICATES reached)
  set(${out_var} "${reached}" PARENT_SCOPE)
endfunction()

include("${CMAKE_CURRENT_LIST_DIR}/../hypha_companions/hypha_companions.cmake")

function(ros2_names target)
  cmake_parse_arguments(ARG "" "" "PACKAGES" ${ARGN})
  if(NOT ARG_PACKAGES OR ARG_UNPARSED_ARGUMENTS)
    message(FATAL_ERROR "ros2_names(${target} PACKAGES <package>...)")
  endif()
  set(out_dir "${CMAKE_CURRENT_BINARY_DIR}/generated/ros2_names")
  set(time_aliases [=[
namespace builtin_interfaces::msg {
using Time = ::hypha_msgs::RosTime;
using Duration = ::hypha_msgs::RosDuration;
}  // namespace builtin_interfaces::msg
]=])

  foreach(package IN LISTS ARG_PACKAGES)
    # where the definitions are: the SDK's directory of the package, or the directories it was declared from
    get_property(dirs GLOBAL PROPERTY HYPHA_STANDARD_DIR_${package})
    if(NOT dirs)
      get_property(dirs GLOBAL PROPERTY HYPHA_DECLARED_DIRS_${package})
    endif()
    if(NOT dirs)
      message(FATAL_ERROR "ros2_names: '${package}' is neither a package of the SDK nor declared by hypha_generate_messages before this call")
    endif()
    set(definitions "")
    foreach(dir IN LISTS dirs)
      file(GLOB_RECURSE found CONFIGURE_DEPENDS "${dir}/*.msg" "${dir}/*.srv")
      list(APPEND definitions ${found})
    endforeach()
    list(REMOVE_DUPLICATES definitions)
    foreach(definition IN LISTS definitions)
      get_filename_component(name "${definition}" NAME_WE)
      get_filename_component(extension "${definition}" LAST_EXT)
      _ros2_names_stem("${name}" stem)
      if(extension STREQUAL ".srv")
        set(kind srv)
        set(aliases "namespace ${package} {\nnamespace srv = ::${package};\nnamespace msg = ::${package};\nusing ${name}_Request = ${name}Request;\nusing ${name}_Response = ${name}Response;\n}  // namespace ${package}\n")
      else()
        set(kind msg)
        set(aliases "namespace ${package} {\nnamespace msg = ::${package};\n}  // namespace ${package}\n")
      endif()
      _ros2_names_reach("${definition}" "${package}" reached)
      list(REMOVE_ITEM reached "${package}")
      foreach(other IN LISTS reached)
        string(APPEND aliases "\nnamespace ${other} {\nnamespace msg = ::${other};\n}  // namespace ${other}\n")
      endforeach()
      set(content "// Written by ports/ros2_names/ros2_names.cmake from the ${package}/${name} definition. Do not edit.\n#pragma once\n\n#include <${package}/${name}.h>\n\n${aliases}\n${time_aliases}")
      # written only when it changes, so a configure does not rebuild what includes it
      set(header "${out_dir}/${package}/${kind}/${stem}.hpp")
      if(EXISTS "${header}")
        file(READ "${header}" before)
      else()
        set(before "")
      endif()
      if(NOT before STREQUAL content)
        file(WRITE "${header}" "${content}")
      endif()
    endforeach()
  endforeach()

  # The sensor_msgs helpers of ports/hypha_companions (point_cloud2_iterator, ...) are in the namespace sensor_msgs, as ROS 2's: the
  # .hpp spelling includes their .h.
  if("sensor_msgs" IN_LIST ARG_PACKAGES)
    foreach(companion point_cloud2_iterator image_encodings distortion_models)
      set(header "${out_dir}/sensor_msgs/${companion}.hpp")
      set(content "// Written by ports/ros2_names/ros2_names.cmake. Do not edit.\n#pragma once\n\n#include <sensor_msgs/${companion}.h>\n")
      if(NOT EXISTS "${header}")
        file(WRITE "${header}" "${content}")
      endif()
    endforeach()
  endif()

  if(NOT TARGET ${target})
    add_library(${target} INTERFACE)
    target_include_directories(${target} INTERFACE "${out_dir}")
  endif()
  if("sensor_msgs" IN_LIST ARG_PACKAGES)
    target_link_libraries(${target} INTERFACE hypha_companions)
  endif()
  # the SDK's headers of each package (a declared package is a target of its own)
  foreach(package IN LISTS ARG_PACKAGES)
    if(TARGET ${package})
      target_link_libraries(${target} INTERFACE ${package})
    endif()
  endforeach()
endfunction()
