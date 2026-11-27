# Upstream: the CTU MRS UAV system, controllers

Repositories of https://github.com/ctu-mrs, branch `ros1` (the newest ROS 1 branch; the code includes `<ros/ros.h>`, the
packages use catkin), each at the commit that the Hypha example `examples/mrs/upstream/` vendors (Hypha `develop`
`43e16a8`). `mrs_uav_controllers` was fetched at that commit into `.upstream/mrs_controllers/mrs_uav_controllers`
(shallow, git-ignored); `mrs_lib`, `mrs_msgs` and `mrs_uav_managers` are the clones of the tracker port in
`.upstream/mrs_trackers/` (the same commits). The files below were compared with the vendored copies of the example:
equal, except `failsafe_controller.cpp` (the example adds one include, `geometry_msgs/QuaternionStamped.h`, marked
`// hypha port`) and `common.h` (the example changes the Eigen include path, marked).

| Repository | Commit | Licence |
|---|---|---|
| `mrs_uav_controllers` | `77c55b4d259472fde45c8ec631b68b90f0ca3419`, "ci: migrate ROS 1 branch trigger from master to ros1" | BSD 3-Clause, `licenses/mrs_uav_controllers.LICENSE` |
| `mrs_uav_managers` | `148650221565a8044d38639cacdfd78f457848d8`, same subject | BSD 3-Clause, `licenses/mrs_uav_managers.LICENSE` |
| `mrs_lib` | `6491fdfb2f75438f34e2ce0f1554a5ac843d1262`, same subject | BSD 3-Clause, `third_party/mrs_lib/LICENSE` |
| `mrs_msgs` | `eb8b64161120259fe997478c3800d44f9186cd1a`, same subject | BSD 3-Clause, `licenses/mrs_msgs.LICENSE` |

Licence as fact: every repository has a `LICENSE` file (BSD 3-Clause, "Copyright (c) 2020, Multi-robot Systems (MRS) group
at Czech Technical University in Prague") and `<license>BSD 3-Clause</license>` in its `package.xml`. The source files carry
no per-file copyright header, so there is no header to keep; the `LICENSE` files are copied beside the code that came from
each repository. The sources agree.

## Files taken

| Upstream file | Lines | In the port |
|---|---|---|
| `mrs_uav_controllers/src/failsafe_controller.cpp` | 551 | `src/failsafe_controller.cpp`, `inc/mrs_uav_controllers/failsafe_controller.h` (the functions in the same order, `updateInactive()`/`updateActive()` are `onUpdateInactive()`/`onUpdateActive()`, which the new base class calls; the class declaration moved to the header; `initialize()` is `FailsafeControllerConfig::read()` and the constructor; `getHeadingSafely()` is a function of the file). The edits are the report's "kept, changed, dropped" table |
| `mrs_uav_controllers/src/common.cpp`, `include/common.h` | 387, 105 | `src/common.cpp`, `inc/mrs_uav_controllers/common.h`. Edits: the includes (the output type, the modalities and the stamp type come from headers of the port; the `Eigen` path as the example does); `ROS_*` to `HYPHA_LOG_*`; the three functions that built a command (`attitudeController`, `attitudeRateController`, `actuatorMixer`) take the stamp as an argument, where upstream read `ros::Time::now()`. **Not taken:** `sanitizeDesiredForce()` and `so3transform()` (67 + 3 lines), which only `Se3Controller` calls; the Se3 port adds them back unchanged |
| `mrs_uav_managers/include/mrs_uav_managers/controller.h` | 148 | `inc/mrs_uav_managers/controller.h` (rewritten as the plain interface of the report; the doc comments of the methods are kept), `control_output.h` (the complete `ControlOutput` and the variant of the nine commands), `result.h` |
| `mrs_uav_managers/include/mrs_uav_managers/control_manager/common_handlers.h` | 85 | only what the controllers read of `CommonHandlers_t`: `inc/mrs_uav_managers/controller_context.h` (`ControllerContext`, `ControlOutputModalities`, `DetailedModelParams`). Not taken: `SafetyArea_t`, `ScopeTimer_t`, `parent_nh`, `uav_name`, `transformer` (a step-only object: a member of `StepContext` when a controller needs it) |
| `mrs_uav_managers/src/control_manager/common/common.cpp` | | not taken: `FailsafeController` calls none of it (`validateControlOutput`, `initializeDefaultOutput` are the manager's; the host of the port has a small version of each: finite check of the attitude rate command, the idle command at the minimum throttle) |
| `mrs_lib/include/mrs_lib/quadratic_throttle_model.h` | 121 | `third_party/mrs_lib/include/mrs_lib/quadratic_throttle_model.h` and `src/quadratic_throttle_model/quadratic_throttle_model.cpp`. Edits: `initialize(ParamLoader&)` deleted (`ControllerContext::read` makes the same two choices of constructor from the same keys); the two functions moved to the `.cpp` and `ROS_ERROR_THROTTLE` is `HYPHA_LOG_ERROR_THROTTLE` there, because the module of a log line is the one of its translation unit |
| `mrs_lib/include/mrs_lib/attitude_converter.h`, `src/attitude_converter/attitude_converter.cpp`, `geometry/cyclic.h`, `geometry/misc.h`, `src/geometry/misc.cpp`, `include/mrs_lib/utils.h`, `src/utils/utils.cpp` | | `third_party/mrs_lib/`: the copies of `ports/mrs_trackers/third_party/mrs_lib`, with the edits listed in its `UPSTREAM.md` (`cp -R`, no change here; `diff -r` between the two is empty except the throttle model) |
| `mrs_msgs/msg/*.msg` | 20 files | `msg/mrs_msgs/`, unchanged: the 9 of the tracker port, `HwApi{Actuator,ControlGroup,AttitudeRate,Attitude,AccelerationHdgRate,AccelerationHdg,VelocityHdgRate,VelocityHdg,Position}Cmd`, `ControllerDiagnostics`, `ControllerStatus` |
| `mrs_uav_managers/include/mrs_uav_managers/tracker.h` (`Result`), the tracker port's `ticker.h`, `step_context.h` | | `inc/mrs_uav_managers/ticker.h` is the file of `ports/mrs_trackers` unchanged (`cmp` is empty); `step_context.h` is that file with one member added (`hw_api_orientation`); `result.h` is the struct `Result` of the tracker port's `tracker.h` in a header of its own |

Not used: `include/pid.hpp` (`FailsafeController` includes no PID; `Se3Controller` does).

Upstream tests of this class (`mrs_uav_controllers/test/failsafe_controller/`, `test/modalities/`): two gtest programs on
`mrs_uav_testing::TestGeneric`: they need the simulator, the whole MRS system and a ROS master. `failsafe_controller`: activate
mid-air, call the `failsafe` service, wait until the active controller is `FailsafeController` (`EmergencyController` for
the position modality), wait until the output is disabled (the UAV landed); it runs for each of the nine `hw_api` modalities
of `test/failsafe_controller/config/hw_api/`. `modalities`: flight to a point, "flying normally" after 5 s (not a test of
this class). Not ported; the report says what replaces the first (the tests of the nine modalities, the descent, the
reference comparison in all nine). The vetting said that no upstream test exists in the vendored tree: it does exist in the
repository, in `test/`, which the example does not vendor.

## tf2 LinearMath (`third_party/tf2/`)

The directory of `ports/mrs_trackers/third_party/tf2`, unchanged: `diff -r` is empty. See its `UPSTREAM.md`.
