# Upstream: the CTU MRS UAV system, trackers

Four repositories of https://github.com/ctu-mrs, branch `ros1` (the newest ROS 1 branch; the code includes
`<ros/ros.h>`, the packages use catkin), each at the commit that the Hypha example `examples/mrs/upstream/`
vendors (Hypha `develop` `43e16a8`). Each was also fetched at that commit into `.upstream/mrs_trackers/<repository>`
(shallow, git-ignored) and the files below were compared with the vendored copies: equal unless said.

| Repository | Commit | Licence |
|---|---|---|
| `mrs_uav_trackers` | `67aceba2ea7cbdc2a3d5d58987e214fc5f3f9b89`, "ci: migrate ROS 1 branch trigger from master to ros1" | BSD 3-Clause, `licenses/mrs_uav_trackers.LICENSE` |
| `mrs_uav_managers` | `148650221565a8044d38639cacdfd78f457848d8`, same subject | BSD 3-Clause, `licenses/mrs_uav_managers.LICENSE` |
| `mrs_lib` | `6491fdfb2f75438f34e2ce0f1554a5ac843d1262`, same subject | BSD 3-Clause, `third_party/mrs_lib/LICENSE` |
| `mrs_msgs` | `eb8b64161120259fe997478c3800d44f9186cd1a`, same subject | BSD 3-Clause, `licenses/mrs_msgs.LICENSE` |

Licence as fact: every repository has a `LICENSE` file (BSD 3-Clause, "Copyright (c) 2020, Multi-robot Systems (MRS)
group at Czech Technical University in Prague") and `<license>BSD 3-Clause</license>` in its `package.xml`. The
source files carry no per-file copyright header (`grep -il "copyright\|licen"` finds none in the files below), so
there is no header to keep; the `LICENSE` files are copied beside the code that came from each repository. The three
sources agree.

## Files taken

| Upstream file | Lines | In the port |
|---|---|---|
| `mrs_uav_trackers/src/line_tracker/line_tracker.cpp` | 1280 | `src/line_tracker.cpp` (the functions, same names and order except `update()` -> `onUpdate()` and `mainTimer()` -> `onLoop()`, which the new base class `Tracker::update()` calls; the class declaration moved to `inc/mrs_uav_trackers/line_tracker.h`). The edits are the report's "kept, changed, dropped" table |
| `mrs_uav_managers/src/null_tracker.cpp` | 248 | `src/null_tracker.cpp`, `inc/mrs_uav_managers/null_tracker.h` |
| `mrs_uav_managers/include/mrs_uav_managers/tracker.h` | 212 | `inc/mrs_uav_managers/tracker.h`: rewritten as the plain interface of the report; the doc comments of the methods are kept |
| `mrs_uav_managers/include/mrs_uav_managers/controller.h` | 151 | only the three optional fields of `Controller::ControlOutput` that a tracker may read, `inc/mrs_uav_managers/control_output.h` |
| `mrs_lib/include/mrs_lib/attitude_converter.h`, `src/attitude_converter/attitude_converter.cpp` | 593, 541 | `third_party/mrs_lib/`. Edits: the includes of `tf2_ros`, `tf2_eigen`, `tf2_geometry_msgs`, `tf` and `tf_conversions` replaced by the copied LinearMath and the `geometry_msgs` headers; the `tf::Quaternion` constructor and conversion removed (as the vendored copy of the Hypha example does); the 3 `ROS_ERROR` calls are `HYPHA_LOG_ERROR` with `HYPHA_LOG_MODULE_INIT`. The include and removal edits are marked `// hypha port:`; the log calls are not |
| `mrs_lib/include/mrs_lib/geometry/cyclic.h`, `geometry/misc.h`, `src/geometry/misc.cpp`, `include/mrs_lib/utils.h`, `src/utils/utils.cpp` | 528, 372, 185, 145, 17 | `third_party/mrs_lib/`, unchanged |
| `mrs_msgs/msg/*/{UavState,TrackerCommand,TrackerStatus,Reference,ReferenceStamped,DynamicsConstraints,VelocityReference,TrajectoryReference}.msg`, `msg/mpc_tracker/MpcPredictionFullState.msg` | 9 files | `msg/mrs_msgs/`, unchanged (`MpcPredictionFullState` is a field of `TrackerCommand`). Generated with `hypha_generate_messages` |

Not taken from `mrs_uav_managers`: `control_manager/common_handlers.h`, `private_handlers.h` (the handles of a plugin to the
ROS manager: see the report), and everything else of `ControlManager`.

Upstream tests of these classes: `mrs_uav_trackers/test/line_tracker/line_tracker_goto/` (gtest on `mrs_uav_testing::TestGeneric`:
it needs the simulator, the whole MRS system and a ROS master: activate mid-air, `gotoRel(10, 1, 2, 1.5)`, wait 5 s, check
"flying normally"). Not ported; the report says what replaces it. `NullTracker` has none.

## tf2 LinearMath (`third_party/tf2/`)

| | |
|---|---|
| URL | https://github.com/ros/geometry2.git |
| Branch, commit | `noetic-devel`, `8fef92a6b56a26e2b5be58d4d5c84dc4de5ee696` (named by `examples/mrs/upstream/geometry2/README.md`; not fetched here: the files are the copy of that example) |
| Files | `tf2/include/tf2/LinearMath/{Matrix3x3,MinMax,QuadWord,Quaternion,Scalar,Vector3,Transform}.h` |
| Edits | guide section 5: `#include <ros/macros.h>` deleted and `ROS_DEPRECATED` to `[[deprecated]]` in `Matrix3x3.h` and `Quaternion.h` (2 + 3 lines). The result equals `ports/robot_localization/third_party/tf2/LinearMath` (`diff -r` is empty) |
| Licence | the Bullet zlib licence each header carries; `third_party/tf2/LICENSE` |
