# tier4_perception_msgs

Not a port (no CMakeLists.txt): `DetectedObjectsWithFeature`, `DetectedObjectWithFeature` and `Feature` of `tier4_perception_msgs`
(`tier4_autoware_msgs` 1.0.0-alpha, Apache License 2.0), as they are; upstream has them in `msg/object_recognition/`, the generator reads a flat
directory. Shared by the ports that send or read the clusters (`autoware_euclidean_cluster`, `autoware_shape_estimation`), as
`ports/autoware_perception_msgs/` is.
