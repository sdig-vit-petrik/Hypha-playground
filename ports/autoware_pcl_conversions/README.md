# autoware_pcl_conversions

Not a port (no CMakeLists.txt): the one header `inc/autoware_pcl_conversions/hypha_pcl_conversions.hpp`, which the ports that read
or build a `PointCloud2` with PCL include (`autoware_ground_filter`, `autoware_euclidean_cluster`). It is the part of
`pcl_conversions` (perception_pcl, a ROS package) that they call, written for the SDK's `PointCloud2` (a message or a `View` of one):
`pcl::getFieldIndex`, `pcl::toROSMsg`, `pcl::fromROSMsg`. It is not from an upstream file; it is the stand-in, as
`UPSTREAM.md` of each of the two ports says.
