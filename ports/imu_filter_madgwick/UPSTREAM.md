# Upstream

| | |
|---|---|
| URL | https://github.com/CCNYRoboticsLab/imu_tools.git |
| Branch | `noetic` |
| Commit | `47f360fad88b33c7dcd7f4d631b4a570b187a9f4` |
| Package | `imu_filter_madgwick` (directory of the repository) |
| Clone | `.upstream/imu_filter_madgwick` (read-only) |

Second upstream: tf2 `LinearMath` headers, for the copy in `third_party/tf2/LinearMath/`.

| | |
|---|---|
| URL | https://github.com/ros/geometry2.git |
| Branch | `noetic-devel` |
| Commit | `8fef92a6b56a26e2b5be58d4d5c84dc4de5ee696` |
| Directory | `tf2/include/tf2/LinearMath` (clone `.upstream/geometry2`) |

## Files taken

Node and logic (in scope; `upstream_lines` in `METRICS` counts these eight files):

| Upstream file | Port file | How |
|---|---|---|
| `imu_filter_madgwick/src/imu_filter_node.cpp` | `src/imu_filter_node.cpp` | `main` replaced by one `hypha::runNode` call; licence header kept |
| `imu_filter_madgwick/include/imu_filter_madgwick/imu_filter_ros.h` | `inc/imu_filter_madgwick/imu_filter_ros.h` | class ports and state kept; ROS members removed |
| `imu_filter_madgwick/src/imu_filter_ros.cpp` | `src/imu_filter_ros.cpp` | node logic kept; ROS glue replaced (see the report) |
| `imu_filter_madgwick/src/imu_filter.cpp` | `src/imu_filter.cpp` | unchanged |
| `imu_filter_madgwick/include/imu_filter_madgwick/imu_filter.h` | `inc/imu_filter_madgwick/imu_filter.h` | unchanged |
| `imu_filter_madgwick/src/stateless_orientation.cpp` | `src/stateless_orientation.cpp` | two tf2 includes removed; `tf2::convert` line replaced by four field copies |
| `imu_filter_madgwick/include/imu_filter_madgwick/stateless_orientation.h` | `inc/imu_filter_madgwick/stateless_orientation.h` | unchanged |
| `imu_filter_madgwick/include/imu_filter_madgwick/world_frame.h` | `inc/imu_filter_madgwick/world_frame.h` | unchanged |

Tests (kept, with their assertions and names; unchanged in every byte):

| Upstream file | Port file |
|---|---|
| `imu_filter_madgwick/test/madgwick_test.cpp` | `test/madgwick_test.cpp` |
| `imu_filter_madgwick/test/stateless_orientation_test.cpp` | `test/stateless_orientation_test.cpp` |
| `imu_filter_madgwick/test/test_helpers.h` | `test/test_helpers.h` |

tf2 `LinearMath` (copied, third-party, licence in each header): `Matrix3x3.h`, `MinMax.h`,
`QuadWord.h`, `Quaternion.h`, `Scalar.h`, `Vector3.h` into `third_party/tf2/LinearMath/`.
Edits, only on ROS lines: `#include <ros/macros.h>` deleted (Matrix3x3.h, Quaternion.h), and
`ROS_DEPRECATED` replaced by `[[deprecated]]` (Matrix3x3.h, Quaternion.h). `Transform.h` is
not copied: nothing in the port uses it.

Not taken: `imu_filter_nodelet.*` and `src/imu_filter_nodelet.cpp` (nodelet wrapper), `cfg/`
(dynamic_reconfigure; its defaults are in `config/imu_filter_madgwick.toml`), `launch/`,
`sample/` (ROS bags), `rviz_imu_plugin/`, `imu_complementary_filter/`, `imu_tools/`.

## Licence (as fact)

- Repository `LICENSE`: "The imu_filter_madgwick package is licensed under the GNU General
  Public Licence v3 or later" (`LICENSE.gplv3`); the rest of the repository is 3-clause BSD
  (`LICENSE.bsd`).
- `imu_filter_madgwick/package.xml`: `<license>GPL</license>`, no version.
- `imu_tools/package.xml`: `<license>BSD, GPL</license>`.
- File headers of `imu_filter_madgwick` sources: GPL, "either version 3 of the License, or
  (at your option) any later version". The test files have no header.
- Disagreement: the package.xml tag names no version; the headers and the root LICENSE say
  GPLv3 or later. The port keeps the headers and the root LICENSE.
- tf2 `LinearMath` headers: each carries its own licence text (zlib-style, "Copyright (c)
  2003-2006 Gino van den Bergen / Erwin Coumans"). `geometry2/tf2/package.xml`: `<license>BSD</license>`.
