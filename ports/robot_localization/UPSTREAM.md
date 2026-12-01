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

Copied from the commit with the licence headers kept, then edited.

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
| `src/ros_filter.cpp` | 3354 | `src/ros_filter.cpp` (`RosEkf`: the callbacks, the integration and the update, the parameters read in the constructor) and `src/measurement_preparation.cpp` (`preparePose`, `prepareTwist`, `prepareAcceleration`, `copyCovariance`, `forceTwoD`). Logic kept; ROS glue replaced; see the report for the line counts |
| `include/robot_localization/ros_filter.h` | 776 | `inc/robot_localization/ros_filter.h` (the class, its data members and doc comments; the template and the ROS handles gone; of the diagnostics, the frequency diagnostic of `odometry/filtered` is kept, on the `diagnostics` output with `print_diagnostics`, and the filter's own task "Filter diagnostic updater" is not ported) and `inc/robot_localization/measurement_preparation.h` |
| `src/ros_filter_utilities.cpp`, `include/robot_localization/ros_filter_utilities.h` | 206, 141 | `src/ros_filter_utilities.cpp`, `inc/robot_localization/ros_filter_utilities.h`: `lookupTransformSafe` (on `hypha::Transforms`, no timeout), `quatToRPY`, `invertTF`; the `tf2` to message conversions by hand. Not taken: the debug stream operators, `getYaw`, `stateToTF`, `TFtoState` (no caller) |
| `include/robot_localization/ros_filter_types.h` | 48 | not taken (`RosEkf` is the class) |
| `src/ekf_localization_node.cpp` | 51 | `src/ekf_localization_node.cpp`: `main` is one `hypha::runNode` call |
| `test/test_ekf.cpp` | 135 | `test/test_ekf.cpp`: the test case unchanged; the node is built with a parameter file, `ros::Time` is `hypha::Time`, `main` gone. It needs no ROS master |
| `test/test_ekf_localization_node_interfaces.cpp` | 1075 | `test/test_ekf_localization_node_interfaces.cpp`: the ten test cases with their values and expectations, as steps on a simulated clock (see the report) |
| `angles/include/angles/angles.h` from `github.com/ros/angles` (branch `noetic-devel`, commit `d2f5e3c`, package 1.9.14, BSD, Willow Garage 2008) | 353 | `third_party/angles/angles/angles.h`, a copy, unchanged. The ROS angles package is not installed in the SDK or on this machine. |

tf2 (`LinearMath` and two more headers), copied into `third_party/tf2/`:

| | |
|---|---|
| URL | https://github.com/ros/geometry2.git |
| Branch, commit | `noetic-devel`, `8fef92a6b56a26e2b5be58d4d5c84dc4de5ee696` (clone `.upstream/geometry2`) |
| Files | `tf2/include/tf2/LinearMath/{Matrix3x3,MinMax,QuadWord,Quaternion,Scalar,Vector3,Transform}.h`, `tf2/include/tf2/transform_datatypes.h` |
| Edits | the same ROS-line edits as the copy of `imu_filter_madgwick` (`#include <ros/macros.h>` deleted, `ROS_DEPRECATED` to `[[deprecated]]`, in `Matrix3x3.h`, `Quaternion.h`); `transform_datatypes.h`: `#include "ros/time.h"` to `<hypha_base/time.h>` and `ros::Time` to `hypha::Time` (3 lines). `Transform.h` is unchanged. |
| Licence | each header carries its own (zlib style for `LinearMath`, BSD for `transform_datatypes.h`); `geometry2/tf2/package.xml`: `<license>BSD</license>` |

Not taken: `ukf.*`, `navsat_transform*`, `navsat_conversions.h`, `robot_localization_estimator*`,
`ros_robot_localization_listener*`, `*_nodelet.cpp`, `ukf_localization_node.cpp`, `srv/`,
`launch/`, `params/`, `test_filter_base_diagnostics_timestamps.cpp` (diagnostics, issue #217), the rostest files and the bag files of `test/` (out of scope by the brief; the report lists them).
