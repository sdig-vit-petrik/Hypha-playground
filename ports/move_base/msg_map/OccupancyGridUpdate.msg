# map_msgs/OccupancyGridUpdate of ros-planning/navigation_msgs: a window of an occupancy grid.
# It is the message of the costmaps' `costmap_updates`.
Header header
int32 x
int32 y
uint32 width
uint32 height
int8[] data
