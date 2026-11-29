# Upstream: applanix_driver

| | |
|---|---|
| URL | https://github.com/autowarefoundation/applanix |
| Branch | `main` |
| Commit | `6689c1ba2796b2c6cc77a6e9c5dd1c1507d8f862` (6689c1b) |
| Package | `applanix_driver` (and its messages, `applanix_msgs`) |
| Source | `.upstream/applanix`, cloned from the URL by `scripts/fetch-vendor.sh` at the commit above |

Not taken from any earlier copy or port of the package. `LICENSE` is the repository's (Apache License 2.0, LeoDrive.ai). The Autoware orientation
message is `ports/autoware_sensing_msgs/` (the files are the same as the repository's copy of `autoware_sensing_msgs`).

## Files taken from upstream

As they are, but for the one file of edit 1: `include/applanix_driver/` (the GSOF types `gsof/`, `math.h`, `parser_interface.h`, `utils/byteswap.h`),
`include/util/` (`status.h`, `ros_time_source.h`, `wise_enum/`), `include/applanix_driver_ros/conversions.h`, `include/network/{network,pcap_reader}.h`,
`src/applanix_driver/gsof/*.cpp` (the parsers of the stream, the packets, the messages), `src/util/status.cpp`, `src/applanix_driver_ros/conversions.cpp`
(`fc488dde`), `src/network/pcap_reader.cpp` (for the test only), `test/test_gsof.cpp` (`ed2dd6b7`),
`test/test_byteswap.cpp` (`500553b0`) and the three captures `test_gsof` opens (`test/data/*.pcapng`); `msg/applanix_msgs/` and
`srv/applanix_msgs/` (the package's `msg/` and `srv/`).

| File | SHA-256 of the upstream file | Edit |
|---|---|---|
| `include/applanix_driver/utils/byteswap.h` | `4127c6de` | 1 |

## Edits

1. **`<byteswap.h>` is glibc's.** Where it is missing (macOS) `bswap_16`, `bswap_32` and `bswap_64` are the compilers' builtins of the same
   meaning (`__builtin_bswap16` ...).

## Not taken

The TCP and UDP clients of the device (`network/` but the pcap reader, `lvx_client.{h,cpp}`), the `rclcpp` node (`lvx_client_ros.{hpp,cpp}`,
`lvx_client_node_ros.cpp`), `test_applanix_driver.cpp` (it constructs that node), the captures no test opens, the launch files. `lvx_ip` and `port` are
not parameters.

## Stand-ins (`inc/`, `third_party/`)

`rclcpp/time.hpp` and `rclcpp/logging.hpp` (`rclcpp::Time` of seconds and nanoseconds, and of a count of nanoseconds; `logging.hpp` is included, not used) of `ports/rclcpp_stand_in/`, shared by the ports,
`tf2/LinearMath` (the six headers of `imu_filter_madgwick`), `tf2_geometry_msgs/tf2_geometry_msgs.hpp` (`tf2::toMsg` of a quaternion and the LinearMath
types the real header brings). GeographicLib is the system's; libpcap and Boost.Asio's buffer are the test's (where libpcap is).

## The replay (written for the port)

A bag of the Leo Drive Isuzu vehicle holds the INS solution as the driver published it, `applanix_msgs/NavigationSolutionGsof49` (and `...Gsof50`), not the
GSOF stream. `src/gsof_from_ros.{hpp,cpp}` turns those messages back into the records the driver parsed (`InsSolution`, `InsSolutionRms`): the inverse of
upstream's `toRosMessage`, field for field, tested against it (`toRosMessage(fromRosMessage(m))` is `m`). `inc/applanix_driver_replay/lvx_client_replay_node.h`,
`src/lvx_client_replay_node.cpp` is a triggered cycle that does, for each GSOF 49 of a step, what upstream's callbacks registered for it do, in their order,
with upstream's conversions: keep the record (and the origin of the local Cartesian plane at the first), the fix and the odometry (and its transform) and the
IMU, the record again, the orientation of Autoware, the twist; and keeps the last GSOF 50 (its RMS give the covariances). The parameters are upstream's names
and defaults; `time_source = "now"` is the time of the step. The services `set_origin` and `reset_origin` are upstream's.

## Upstream's own bugs (kept, documented)

- `utm_` (`std::optional<GeographicLib::UTMUPS>`) is never set, and `toOdometry` is given `*utm_`. `UTMUPS` has static functions only (and no constructor),
  so the call through the reference reads nothing; the port keeps the same member.
- `toOdometry` with `global_pose` calls `utm.Forward(lla.latitude, lla.latitude, ...)`: the latitude twice, so the odometry's position is not the UTM of the
  fix. `systems/autoware` uses the fix, the orientation and the twist, not the odometry.
- `config/lvx_client_params.param.yaml` sets `base_frame_id`; the node declares `base_frame`, so the yaml's value is never read (both are `base_link`).
  `publish_tf` is `false` in the yaml and `true` as the node's default: the shipped TOML has the yaml's `false`.

## Tests

| File | Source |
|---|---|
| `test/test_gsof.cpp`, `test/test_byteswap.cpp` | upstream's, as they are: the GSOF parsing of captured packets, the byte swaps |
| `test/test_lvx_client_replay_step.cpp` | the inverse of `toRosMessage`; the outputs of a record (frames, the time of the step, the speed); the RMS in use; ten records of a step; the services |
| `test/startup_exit_code.cmake` | a wrong type, an unread key, a malformed file, no file: exit 78; a second argument: exit 2; the shipped file: it runs |

On the bag (`isuzu-localization.mcap` of all-sensors bag 4): the recorded records decode with these messages, and the twist is the INS speed (7.6 m/s).
