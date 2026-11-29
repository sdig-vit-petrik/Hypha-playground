# Upstream: autoware_euclidean_cluster

| | |
|---|---|
| URL | https://github.com/autowarefoundation/autoware_universe |
| Tag | `0.53.2` |
| Commit | `62a5739d4d5a34f27f6aa15702c8ff59fa4d862c` (62a5739) |
| Package | `perception/autoware_euclidean_cluster` (the `euclidean_cluster` and the `voxel_grid_based_euclidean_cluster`; the `label_based_euclidean_cluster` is not taken) |
| Source | `.upstream/autoware_universe` (sparse), cloned from the URL by `scripts/fetch-vendor.sh` at the commit above |

Not taken from any earlier copy or port of the package. The messages come from `autoware_msgs` (1.13.0), `tier4_autoware_msgs`
(`1.0.0-alpha`, `ed0b9e86ff72598178c9030ec1b52515ef98d69a`) and `autoware_internal_msgs` (1.16.0), cloned by `scripts/fetch-vendor.sh`;
`third_party/` has headers of `autoware_core`, `autoware_utils` and point_cloud_msg_wrapper that the upstream test needs.

## Licence (as fact)

- `LICENSE` of this directory is the `LICENSE` of `autoware_universe`: Apache License, Version 2.0 (the same as `autoware_core`'s).
- `third_party/autoware_utils_system/LICENSE` is that of `autoware_utils` (Apache 2.0); `third_party/point_cloud_msg_wrapper/LICENSE`
  that of point_cloud_msg_wrapper (Apache 2.0, Apex.AI). The messages are Apache 2.0.

## Files taken from upstream

Every edited line is preceded by a `// hypha port:` comment; the numbers are the changed lines of `diff` with the upstream file,
comments included.

| File (upstream path in `perception/autoware_euclidean_cluster/`) | Changed lines | SHA-256 of the upstream file | Edits |
|---|---|---|---|
| `src/utils.cpp` (`lib/utils.cpp`), `src/autoware/euclidean_cluster/utils.hpp` (`include/autoware/euclidean_cluster/`) | 13, 0 | `179f0e1f`, `fec5c314` | 5 |
| `src/euclidean_cluster.cpp` (`lib/`) | 2 | `07cfad2c` | 1 |
| `src/voxel_grid_based_euclidean_cluster.cpp` (`lib/`) | 10 | `4d5f6669` | 1, 5 |
| `src/autoware/euclidean_cluster/euclidean_cluster.hpp` | 2 | `4e6d02a3` | 1 |
| `src/autoware/euclidean_cluster/euclidean_cluster_interface.hpp` | 7 | `1c2bc1ab` | 1 |
| `src/autoware/euclidean_cluster/voxel_grid_based_euclidean_cluster.hpp` | 2 | `e18e8fb5` | 1 |
| `test/test_voxel_grid_based_euclidean_cluster.cpp` | 24 | `ba3361eb` | 2, 3 |

Messages, as they are (the SDK generates the types; the directories are shared, `ports/autoware_perception_msgs/msg/` and `ports/tier4_perception_msgs/msg/`): `autoware_perception_msgs` `DetectedObject.msg` `11444ed9`,
`DetectedObjectKinematics.msg` `72ab462d`, `ObjectClassification.msg` `f9f287e1`, `Shape.msg` `869b273e` (of `autoware_msgs` 1.13.0);
`tier4_perception_msgs` `DetectedObjectWithFeature.msg` `f24f2256`, `DetectedObjectsWithFeature.msg` `caac7351`, `Feature.msg` `a89eba55`
(of `tier4_perception_msgs/msg/object_recognition/`, which the generator reads flat). `Float64Stamped.msg` (`b35138c0`, edit 4) is in `ports/autoware_internal_debug_msgs/`, which the ports share.

Headers of other packages (`third_party/`), unchanged: `autoware_point_types/` (`autoware_core` 1.10.0, `common/autoware_point_types/include/`),
`point_cloud_msg_wrapper/` (with the one edit of `autoware_ground_filter`: `<algorithm>`), `autoware_utils_system/stop_watch.hpp`
(`autoware_utils` 1.11.0). They are the ones of `autoware_ground_filter` and `autoware_ekf_localizer`.

## Edits

1. **A cloud is read in place, as a view** (`hypha::ViewPtr<PointCloud2>`, as in `autoware_ground_filter`): `PointCloud2ConstPtr` is
   declared in `euclidean_cluster_interface.hpp`, and the five `sensor_msgs::msg::PointCloud2::ConstSharedPtr` parameters of the
   interface and the two clusterings (header and source) take it. The upstream test's `make_shared<PointCloud2>` converts to it.
2. **`std::experimental::randint`** is libstdc++'s; the test has its own `randint` of `<random>` (a thread's engine, the same range).
3. **The time of a message** in the test: `stamp.secs`, `stamp.nsecs` of the SDK for `sec`, `nanosec`.
4. **The time of a message** in `Float64Stamped.msg`: the SDK has no `builtin_interfaces`; `time`.
5. **A cluster's cloud is moved into its object, not copied**: upstream copies each cluster's cloud into the
   `DetectedObjectWithFeature` and the object into the message (`feature.cluster = cluster`, `push_back(feature_object)`), two copies
   of every point of every cluster. Both are moves (`convertPointCloudClusters2Msg` and the voxel clustering); the centroid is read
   from the object's cloud. The message itself is serialized by the send: it has no single array to write in place.

## Stand-ins (`inc/`)

What upstream takes from ROS packages, for the core and the test to compile as they are:

| Header | What it gives |
|---|---|
| `rclcpp/rclcpp.hpp`, `rclcpp/node.hpp`, `rclcpp/time.hpp` | `rclcpp::Time` and `Duration` of `ports/rclcpp_stand_in/`, shared by the ports (the includes of the core's headers) |
| `pcl_conversions/pcl_conversions.h` (forwards to `ports/autoware_pcl_conversions/`, shared with `autoware_ground_filter`) | `pcl::fromROSMsg` of a message or a view and `pcl::toROSMsg`, for the SDK's PointCloud2 |
| `sensor_msgs/point_cloud2_iterator.hpp` | `PointCloud2Iterator`, `PointCloud2ConstIterator` and `PointCloud2Modifier` of sensor_msgs, for the SDK's PointCloud2: the semantics of the package (the iterator reads a field, `r`, `g`, `b`, `a` are bytes of `rgb`/`rgba`, the modifier lays the fields one after the other and sizes the data) |

## The nodes (written for the port)

`inc/autoware_euclidean_cluster/{cluster_node.h,qos.h}`, `src/cluster_node.cpp`, the two `main`s: one template over the clustering
(`EuclideanClusterNode`, `VoxelGridBasedEuclideanClusterNode`), each a triggered cycle that does what upstream's `onPointCloud` does:
the empty cloud is an empty list of objects with its header; otherwise the clusters, `output` with the header of the cloud, the debug
cloud when it has a subscriber (`Output::hasSubscribers`), and the three debug numbers (cyclic time, processing time, pipeline latency
against the time of the step). The parameters are the upstream names in `config/autoware_*.toml`; `max_queue_size` (1 to 3, the depth of
`hypha::cloudQos`) and `output_max_bytes` (the bound of the output's shared memory) are added. The input is on `hypha::cloudQos`, the
SDK's policy of a point cloud, as every cloud port of a chain of nodes has to be (a topic refuses a port that names another policy).

Added by the issue (#12), not upstream: a `DiagnosticUpdater` task `status`, once a second: the clouds processed, the empty clouds,
the clusters of the last cloud; always OK.

## A property of the core (upstream's)

`VoxelGridBasedEuclideanCluster` shuffles the points with `static std::default_random_engine rng(42)`: one engine for the process, so what a cloud
keeps of the points of a voxel of a large cluster (`large_cluster_max_points_per_voxel`) depends on the clouds the process clustered before. The
clusters (their number, sizes and centroids to the voxel) do not; the repeat test of `systems/autoware` checks those.

## Not taken

`label_based_euclidean_cluster` (the label-based clustering and the confusable cluster merger: it needs a labelled input and the
shape-estimation package), the nodes of upstream (`src/*_node.{hpp,cpp}`), the other tests, the launch files.

## Tests

| File | Source |
|---|---|
| `test/test_voxel_grid_based_euclidean_cluster.cpp` | upstream's, 6 cases, edits 2 and 3 |
| `test/test_cluster_step.cpp` | both nodes through `StepHarness` with their shipped parameter files (5 cases each): the blobs are objects and a lone point is none, the tolerance separates, an empty cloud, the diagnostics, the debug numbers |
| `test/startup_exit_code.cmake` | each process refuses a missing, ill-typed, out-of-range, unread or malformed parameter file with exit 78 and a second argument with exit 2 |
