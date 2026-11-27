# Upstream: robot_localization

| | |
|---|---|
| URL | https://github.com/cra-ros-pkg/robot_localization.git |
| Branch | `noetic-devel` (the newest ROS 1 branch; includes `<ros/ros.h>`, `package.xml` uses catkin) |
| Commit | `9ef26a57fafd9b97c135a7e07f52cf0168e94178`, subject `Treat external dependencies as SYSTEM ones (#913)` |
| Package version | 2.7.7 (`package.xml`, `<version>`) |
| Clone | `.upstream/robot_localization` (full clone, detached at the commit, read-only) |
| Licence | BSD (`LICENSE`: "developed by Charles River Analytics ... released under the BSD license"; `package.xml`: `<license>BSD</license>`; the file headers are the BSD 3-clause text of Charles River Analytics, 2014-2016). The three sources agree. |

## Files taken

Copied from the commit with the licence headers kept, then edited as `reports/robot_localization.md` lists.

| Upstream file | Upstream lines | In the port |
|---|---|---|
| `src/ekf.cpp` | 389 | `src/ekf.cpp` (one edit: the unused `#include <XmlRpcException.h>` and the blank line before it, 2 lines) |
| `src/filter_base.cpp` | 403 | `src/filter_base.cpp` (unchanged) |
| `src/filter_utilities.cpp` | 138 | `src/filter_utilities.cpp` (unchanged; `clampRotation` calls `angles::normalize_angle`, see the angles row) |
| `include/robot_localization/ekf.h` | 87 | `inc/robot_localization/ekf.h` (unchanged) |
| `include/robot_localization/filter_base.h` | 534 | `inc/robot_localization/filter_base.h` (unchanged; keeps `boost::shared_ptr`, guide section 5) |
| `include/robot_localization/filter_utilities.h` | 71 | `inc/robot_localization/filter_utilities.h` (unchanged) |
| `include/robot_localization/filter_common.h` | 97 | `inc/robot_localization/filter_common.h` (unchanged) |
| `test/test_filter_base.cpp` | 216 | `test/test_filter_base.cpp` (unchanged; its own `main`, no ROS) |
| `src/ros_filter.cpp`, `include/robot_localization/ros_filter.h`, `src/ros_filter_utilities.cpp`, `include/robot_localization/ros_filter_utilities.h`, `include/robot_localization/ros_filter_types.h`, `src/ekf_localization_node.cpp` | 3354, 776, 206, 141, 48, 51 | not yet taken (the node; see the report) |
| `angles/include/angles/angles.h` from `github.com/ros/angles` (branch `noetic-devel`, commit `d2f5e3c`, package 1.9.14, BSD, Willow Garage 2008) | 353 | `third_party/angles/angles/angles.h`, a copy, unchanged. The ROS angles package is not installed in the SDK or on this machine. |

Not taken: `ukf.*`, `navsat_transform*`, `navsat_conversions.h`, `robot_localization_estimator*`,
`ros_robot_localization_listener*`, `*_nodelet.cpp`, `ukf_localization_node.cpp`, `srv/`,
`launch/`, `params/`, the rostest files and the bag files of `test/` (out of scope by the brief).
