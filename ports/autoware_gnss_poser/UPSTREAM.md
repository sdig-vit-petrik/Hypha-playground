# Upstream: autoware_gnss_poser

| | |
|---|---|
| URL | https://github.com/autowarefoundation/autoware_core |
| Tag | `1.10.0` |
| Commit | `384bcd47e6d2fd21e5954a915153aa5303b34a53` (384bcd4) |
| Packages | `sensing/autoware_gnss_poser` (the poser), `common/autoware_geography_utils` (the projection and the height) |
| Source | `.upstream/autoware_core`, cloned from the URL by `scripts/fetch-vendor.sh` at the commit above |

Not taken from any earlier copy or port of the package. Four other upstream trees give the map projections and the
messages, each cloned by `scripts/fetch-vendor.sh` (below). The projection of the map is Lanelet2's: `autoware_geography_utils`
builds a `lanelet::Projector` (MGRS, UTM, local Cartesian, transverse Mercator) and the poser projects with it, so the
parts of Lanelet2 and of `autoware_lanelet2_extension` that make the projectors are carried as they are.

## Licence (as fact)

- `LICENSE` of this directory is the `LICENSE` of `autoware_core`: Apache License, Version 2.0. `NOTICE` is not copied.
- `third_party/lanelet2/LICENSE` is that of Lanelet2 (BSD, FZI Forschungszentrum Informatik).
- `third_party/autoware_lanelet2_extension/LICENSE` is that of `autoware_lanelet2_extension` (Apache 2.0).
- `msg/autoware_*`: the messages of `autoware_msgs` (Apache 2.0, the licence above); `BoolStamped` is in `ports/autoware_internal_debug_msgs/`, which the ports share.
- `msg/geographic_msgs/GeoPoint.msg` is of `geographic_info`, BSD by its `package.xml`; that repository has no licence file.

## Files taken from upstream, as they are

Byte for byte; a file that has an edit is in the next table.

| Directory | Upstream | Files (SHA-256, first 8) |
|---|---|---|
| `geography_utils/` | `autoware_core` `common/autoware_geography_utils/` (`include/`, `src/`, `test/`) | `src/height.cpp` `73a0c0c5`, `src/lanelet2_projector.cpp` `14f790bb`, `src/projection.cpp` `ee57c2cb`, `include/.../height.hpp` `a43daede`, `include/.../lanelet2_projector.hpp` `ce8ca955`, `include/.../projection.hpp` `0debf63c`, `test/test_geography_utils.cpp` `b2dbe88f`, `test/test_height.cpp` `a4218177`, `test/test_lanelet2_projector.cpp` `d8139173`, `test/test_projection.cpp` `6ef7cf7d` |
| `third_party/lanelet2/` | Lanelet2 `1.2.2` (`1d88ad28baa5b6962d80642422c0667ae88bfdae`), `.upstream/Lanelet2` | `lanelet2_core/include/lanelet2_core/`: `Attribute.h` `5510b2bd`, `Exceptions.h` `fa6d65fb`, `Forward.h` `e65dbcf0`, `primitives/GPSPoint.h` `addb1aaf`, `primitives/Point.h` `ae808dbf`, `primitives/Primitive.h` `d75807a0`, `primitives/Traits.h` `dee23383`, `utility/HybridMap.h` `70ebb171`, `utility/Optional.h` `10fa9061`, `utility/TransformIterator.h` `06ee8b92`, `utility/Utilities.h` `84f74d63`. `lanelet2_io/include/lanelet2_io/`: `Exceptions.h` `755c066f`, `Projection.h` `64982d2e`. `lanelet2_projection/`: `include/lanelet2_projection/LocalCartesian.h` `d79fc3c4`, `UTM.h` `b348ae2a`, `src/LocalCartesian.cpp` `0a41c270`, `src/UTM.cpp` `b9866df2` |
| `third_party/autoware_lanelet2_extension/` | `autoware_lanelet2_extension` `1.3.0` (`b1df9ed04d361562b08b1a0ac33451c2031b8f8c`), `.upstream/autoware_lanelet2_extension/autoware_lanelet2_extension/` | `include/.../projection/mgrs_projector.hpp` `28ee32cf`, `.../transverse_mercator_projector.hpp` `9a0dab8f`, `src/mgrs_projector.cpp` (`lib/` upstream) `082a1700`, `src/transverse_mercator_projector.cpp` (`lib/` upstream) `675279b1` |
| `../autoware_map_msgs/msg/` (shared) | `autoware_msgs` `1.13.0` (`bb8e7bf5d97168663e0e7b357929e4fcdbd3a967`) | `MapProjectorInfo.msg` `623b338c` |
| `../autoware_sensing_msgs/msg/` (shared) | the same | `GnssInsOrientation.msg` `7184574f`, `GnssInsOrientationStamped.msg` `fcd46b75` |
| `../geographic_msgs/msg/` (shared) | `geographic_info` `1.0.7` (`6ad4ef3fcdc7cfbb50689a873cb9607758f601a4`) | `GeoPoint.msg` `5da33ee9` (the one message the core uses; the package is not carried whole) |

The files of Lanelet2 that are carried are the ones the preprocessor reaches from the four projector sources
(`clang++ -MM`): the rest of Lanelet2 (the map, the routing, the traffic rules, the IO of OSM) is not needed to project a
point and is not here. `lanelet2_core` has headers only for what is used; no source of it is compiled. Boost
(`geometry`, the headers), Eigen and GeographicLib are the system's.

## Files with an edit

| File | SHA-256 of the upstream file | Edits |
|---|---|---|
| `../autoware_internal_debug_msgs/msg/BoolStamped.msg` (shared, see its README) | `151ca27d` | 1 |
| `../autoware_map_msgs/msg/MapProjectorInfo.msg` (shared) | `623b338c` | 4 |

## The core: `src/gnss_poser.{hpp,cpp}`

Upstream has no core apart from its node: the logic is in the callbacks of `GNSSPoser`
(`src/gnss_poser_node.{hpp,cpp}`, SHA-256 `a730be3e` and `63383ab3`), a class of `rclcpp`. `src/gnss_poser.hpp` and
`src/gnss_poser.cpp` hold what it does, without the node:

- `to_gnss_pose_pub_method`, `is_fixed`, `can_get_covariance`, `get_median_position`, `get_average_position` are upstream's
  functions, the bodies as they are (the first from the constructor's anonymous namespace). `get_quaternion_by_position_difference`
  too, with edit 2.
- `callback_map_projector_info` and `callback_nav_sat_fix` are upstream's callbacks. What they published through
  publishers is the `Result` they return (the three messages, and what the fix came to, for the log line upstream throttles
  per case); the antenna orientation they read from a member is an argument; the lookup of the antenna to the base
  (`get_static_transform`) is a function the node gives. The order of the steps, the gate, the buffer, the orientation and the
  covariance are upstream's.
- The constructor takes the values upstream declares as parameters, and refuses the same ones (`std::invalid_argument`:
  a `gnss_pose_pub_method` that is not 0, 1 or 2; a `buff_epoch` below 1). The node turns that into `hypha::ConfigError`.

The node (`inc/autoware_gnss_poser/gnss_poser_node.h`, `src/gnss_poser_node.cpp`) is native: one cycle that reads the fixes
(`Arrivals`), the projector info and the orientation (`Latest`), the transforms (`Transforms`) and sends what the core
returns. Upstream's `publish_tf` (a `/tf` broadcast of the pose of the base link as `map` to `gnss_base_link`) is in the node.
`autoware_agnocast_wrapper` (zero-copy publishing) is not used: a cycle's `Output` is what it is.

## Edits

1. **The time of a message**: `autoware_internal_debug_msgs/BoolStamped.msg` has `builtin_interfaces/Time stamp`; the SDK
   has no `builtin_interfaces` package and its message generator reads `time`, the type that
   `builtin_interfaces::msg::Time` is an alias of in the generated ROS 2 headers. `time stamp`, a comment says so.
2. **tf2 is not in the SDK**: `tf2::Transform` of the poses and `tf2::Quaternion::setRPY` (core) are Eigen's `Isometry3d`
   and the quaternion of a rotation about z (`z = sin(yaw / 2)`, `w = cos(yaw / 2)`, which is what `setRPY(0, 0, yaw)` gives).
   tf2 reads a quaternion that is not of unit length by its direction; so does `Quaterniond::normalized()`. The upstream test
   of the helpers reads the yaw with `tf2::Matrix3x3::getRPY`; the port reads it with the `atan2` of the quaternion.
3. **The orientation before the first message**: upstream's member `msg_gnss_ins_orientation_stamped_` is a ROS 2 message,
   whose quaternion is the identity until it is set (`geometry_msgs/Quaternion` has `w` 1 by default). The SDK's is all zero, so
   the node sets `w` to 1 where upstream's constructor sets the placeholder RMSE of 1.0. Upstream's own characterization test
   (`InsOrientation_NoMessageYet_IdentityAndUnitCovariance`) says the same behaviour.
4. **The string constants of `MapProjectorInfo`**: `string MGRS = "MGRS"` is, for the message generator of the SDK, the text `"MGRS"` with its
   quotes (the grammar of ROS 1: the value is what follows `=`; ROS 2's strips the quotes). A node that compares
   `projector_type == MapProjectorInfo::MGRS` then never matches what a ROS 2 publisher sends (`MGRS`). The constants are unquoted
   in the file here (7 lines), so their values are the ones of ROS 2. A Hypha issue asks the generator to read ROS 2 files as ROS 2.

## The edits a different bus makes (not a change of the logic)

- The parameters are TOML keys of the shipped `config/autoware_gnss_poser.toml`, with the names and the values of
  `config/gnss_poser.param.yaml`. A missing or ill-typed value, or one that is out of range, stops the node with exit 78.
- `fix` is stale after `silence_ms = 5000` (the upstream node had no limit). `map_projector_info` and `autoware_orientation`
  have none (`silence_ms = 0`): the first is sent once, latched, and the last orientation stays in use, as upstream.
- The topics are the upstream names (`fix`, `autoware_orientation`, `gnss_pose`, `gnss_pose_cov`, `gnss_fixed`,
  `/map/map_projector_info`, `/tf`) with `~/` where upstream's are relative.
- The antenna transform is the lookup of `Transforms` at the stamp of the fix (upstream: `tf2_ros::Buffer`); a missing one,
  or the same frame, is the identity, with the throttled warning upstream logs.
- The vertical datum `EGM2008` needs the geoid data of GeographicLib (`geographiclib-get-geoids egm2008-1`, or the
  `geographiclib-tools` package); without it the conversion throws, as upstream's. The tests of the height skip themselves then,
  as upstream's do.

## Tests

| File | Source |
|---|---|
| `geography_utils/test/*.cpp` | upstream's, as they are: the projections of the four map types, the height conversion |
| `test/test_gnss_poser.cpp` | upstream's `GNSSPoserHelpersTest` of `test/test_gnss_poser_node.cpp` (`449dfde9`): median, average, the quaternion of a displacement, against the core (edit 2 for the yaw) |
| `test/test_gnss_poser_step.cpp` | the cases of upstream's `test_gnss_poser_node_characterization.cpp`, through `StepHarness`: the gate (no projector info, a local projector, no fix), the stamp of the flag, the three methods, the buffer, the two sources of the orientation, the antenna transform and its lookup at the stamp, the covariance, the refusal of a value out of range; a stagnant fix makes no pose ("A life sign on the fix") |
| `test/startup_exit_code.cmake` | the node refuses a missing, ill-typed, out-of-range, unread or malformed parameter file with exit 78 and a second argument with exit 2 |

Not ported: the `rclcpp` cases of the upstream node tests (construction with declared parameters, the QoS of the topics,
`spin_some`), which test the executor and not the poser.

## The topic of the dynamic transforms (added)

`tf_topic` (default `/tf`) is the topic the node's transform input reads; `/tf_static` stays. `systems/autoware` has only static lookups here and sets `tf_topic = ""`: the node reads `/tf_static` only and so does not take part in the
`/tf` it sends (Hypha #404; see `autoware_crop_box_filter`).

## A life sign on the fix (added)

The fix reaches the node through the receiver's driver, a relay. A driver that keeps sending its last fix after the
receiver stopped would feed the node fresh samples of an old measurement, and `silence_ms` does not see it. The stamp of a
fix changes with each measurement, so the port declares it as its life sign (`fix.setAlive(FixStamp{})`), and
`stagnation_ms = 2000` sets the limit. While the input is stagnant the step makes no pose, and the node's `~/state` reports
the input as stagnant (Hypha's failure mode FM-19, `docs/failure-analysis.md`). Upstream has no such check.
