# autoware_map_msgs

Not a port (no CMakeLists.txt): `MapProjectorInfo.msg` of `autoware_map_msgs` (`autoware_msgs` 1.13.0, Apache License 2.0, SHA-256 `623b338c`), shared by
`autoware_gnss_poser` and `autoware_map_projection_loader`. One edit, marked in the file: the string constants are unquoted, because the SDK's
generator reads the text after `=` as it is (ROS 1's grammar), and on the pinned SDK kept the quotes in the values (Hypha #396); the SDK after the fix
refuses a quoted string constant.
