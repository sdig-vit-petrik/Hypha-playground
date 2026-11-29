# autoware_internal_debug_msgs

The messages of `autoware_internal_msgs` 1.16.0 (`autoware_internal_debug_msgs`, Apache License 2.0) that the Autoware ports send:
`BoolStamped` (`autoware_gnss_poser`) and `Float64Stamped` (`autoware_ekf_localizer`, `autoware_euclidean_cluster`). Not a port: no
CMakeLists.txt; the ports declare the package from here, because one build (`systems/autoware`) holds several of them and
`hypha_generate_messages` takes a package from one directory only.

The files are the upstream ones (`autoware_internal_debug_msgs/msg/`, SHA-256 first 8: `BoolStamped.msg` `151ca27d`,
`Float64Stamped.msg` `b35138c0`) with one edit each: `builtin_interfaces/Time stamp` is the SDK's `time`, which the generator
reads (the SDK has no `builtin_interfaces`); a comment says so.
