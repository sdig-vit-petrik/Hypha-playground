# robot_localization: port report

Status: FINISHED WITH OPEN ITEMS. The node (`ekf_localization_node` = `RosFilter<Ekf>`) is ported as a rate
`hypha::CycleNode` named `RosEkf`. All four stages of the brief are done: (1) one odometry and one IMU input give
`odometry/filtered`; (2) the transform output (`odom -> base_link`, or `map -> odom` by `world_frame`); (3) N inputs of
each kind from the configuration; (4) 2D mode, the two 225-number matrices, `sensor_timeout`, the `set_pose` topic
input. No BLOCKER is open. Open items: the checklist boxes marked OPEN, the tests that need bag files (listed below),
the comparison with the ROS node (Step 7 item 7: not run), and the approval of the responses to a missing or stale
input (guide section 7).

`scripts/build.sh robot_localization` exits 0:

```text
100% tests passed, 0 tests failed out of 12
```

## Environment facts

- `HYPHA_COMMIT` names `e92bcf7`. The docs were read from
  `/Users/vitpe/git/Hypha/.claude/worktrees/playground-integration` (HEAD `b851f98`, 24 files and 1251 lines ahead of
  `e92bcf7`, among them `docs/ros1-migration-guide.md`); every API name was checked in `.sdk/include`.
- Upstream: `noetic-devel` at `9ef26a5`, version 2.7.7 (`ports/robot_localization/UPSTREAM.md`).
- Eigen 5.0.1, Boost 1.92.0 (headers) and GTest 1.18.0 were found with `find_package`; nothing was installed.
  `angles` and `tf2` are not in the SDK: their headers are copies (`third_party/`, see `UPSTREAM.md`).
- `HYPHA_DOMAIN=port_robot_localization` (other `port_robot_localization_*` names for the bus tests and the runs) for every
  build, test and run.
- The host was not idle (load average 3 to 6 during the work); every timing number is preliminary.

## Decisions

Target: **`hypha::CycleNode`, a rate cycle at `frequency`** (guide section 3 Step 2: the work runs from a timer;
`periodicUpdate` publishes whether or not a measurement arrived). The inputs are queued `Arrivals` ports (each callback does
work for each message). Not a triggered cycle: upstream's output rate is the timer's, not the inputs'. `main` is one
`hypha::runNode<RobotLocalization::RosEkf>` call (`src/ekf_localization_node.cpp`).

Files (`ports/robot_localization/`): `inc/robot_localization/ros_filter.h`, `src/ros_filter.cpp` (the node class: its
ports first, the parameters in the constructor, `step`, then the callbacks, the integration and the publication);
`inc/.../measurement_preparation.h`, `src/measurement_preparation.cpp` (`preparePose`, `prepareTwist`,
`prepareAcceleration`, `copyCovariance`, `forceTwoD` as plain functions on a `PreparationContext`); `ros_filter_utilities.*`
(the transform lookup, `quatToRPY`, `invertTF`); the filter core (`ekf.cpp`, `filter_base.cpp`, `filter_utilities.cpp`) is
unchanged since the earlier report. Config: `config/ekf_localization_node.toml` (the values of `params/ekf_template.yaml`),
`config/ekf_localization_node.units.toml` (the `hypha launch` unit).

Per upstream item:

| Upstream | Becomes |
|---|---|
| `odomN`, `imuN`, `poseN`, `twistN` subscriptions | `Arrivals` ports, one table `[ports.inputs.<name>]` each; the names are listed in `odom_inputs`, `imu_inputs`, `pose_inputs`, `twist_inputs` (finding 1). `OdomInput`, `ImuInput`, `PoseInput`, `TwistInput` hold port and settings in four `std::deque`s |
| `odomN_config`, `imuN_config`, ... (15 booleans) | key `config` of the input's table, `requiredArray<bool, 15>`; a wrong length refuses the start |
| `_differential`, `_relative`, `_pose_use_child_frame`, `_pose_rejection_threshold`, `_twist_rejection_threshold`, `_linear_acceleration_rejection_threshold`, `_remove_gravitational_acceleration`, `_rejection_threshold` | keys `differential`, `relative`, `pose_use_child_frame`, `pose_rejection_threshold`, ... of the input's table, defaults as upstream (false, no limit); `differential` and `relative` both true keeps the upstream rule (differential wins, warning) |
| `_queue_size` (default 1) | key `per_step` (required, 1 to 32) of the table, the `perStep(n)` of the port. Not the same thing (finding 8) |
| `_nodelay`, `transform_timeout`, `tf_prefix`, `print_diagnostics`, `debug`, `debug_out_file`, `history_length`, `disabled_at_startup`, `use_control` and its keys | not read: a parameter file that sets one is refused at start (exit 78, "unread parameter"). Frames are written in full instead of `tf_prefix` |
| `frequency` | key `frequency`, `setRate(Hz(frequency))` in `setup()`; no `[cycle]` table (one name for one thing: upstream's) |
| `sensor_timeout` | key `sensor_timeout` (default `1 / frequency`), `filter_.setSensorTimeout`; not an input limit (Silence below) |
| `periodicUpdate` | `periodicUpdate(time)` called at the end of `step` |
| `odometry/filtered` publisher | `Output<nav_msgs::Odometry> odometry_filtered` |
| `publish_tf`, the broadcaster | `Output<tf2_msgs::TFMessage> tf` with `optionalTopic`: an empty topic is `publish_tf: false` |
| `publish_acceleration`, `accel/filtered` | `Output<AccelWithCovarianceStamped> accel_filtered`, `optionalTopic` |
| `tfBuffer_`, `tfListener_`, `lookupTransformSafe` | `hypha::Transforms transforms` and `lookupTransformSafe` on it |
| `set_pose` topic | `Arrivals<PoseWithCovarianceStamped> set_pose`, `optionalTopic, advisory`; `setPoseCallback` kept |
| `set_pose`, `enable`, `toggle` services | not ported, one comment naming issue #132; the filter is always enabled and processing (`enabled_`, `toggledOn_` and their branches are gone) |
| diagnostics (`addDiagnostic`, `aggregateDiagnostics`, `freqDiag_`, the warnings in `copyCovariance`) | not ported, one comment each at `periodicUpdate` and `copyCovariance` naming issue #217; each warning that carried a message is a `HYPHA_LOG_WARN_THROTTLE` with the same text |
| `smooth_lagged_data` | refused at start (exit 78) when true; `revertTo`, `saveFilterState`, `clearExpiredHistory`, the two history deques and the `useControl_` part of `integrateMeasurements` are gone |
| control input (`use_control`, `cmd_vel`, `latestControl_`) | not ported (out of scope) |
| frame uniqueness (`ROS_FATAL_COND`, which only logged) | the start is refused (`ConfigError`, exit 78): fail restrictive. Behaviour change |
| an input listed whose update variables are all false (upstream warned and did not subscribe) | the start is refused: the list says the input is wanted. Behaviour change |
| `initial_state` (15 numbers), `process_noise_covariance`, `initial_estimate_covariance` (225 numbers) | `optionalArray<double, 15>` and `optionalArray<double, 225>`; a wrong length refuses the start where upstream logged and used the default |
| dynamic reconfigure, UKF, `navsat_transform` | the EKF node has no dynamic reconfigure; the other two are other nodes, not taken |

## Logic and glue

Method: for each function of `ros_filter.cpp` and `ros_filter_utilities.cpp` the non-blank lines of the upstream function
and of its port were compared with `difflib.SequenceMatcher` on whitespace-stripped lines (script left out of the port).
"Same" is an identical line, "changed" a line replaced, "dropped" an upstream line with no counterpart.

| Function | Upstream | Same | Changed | Dropped |
|---|---|---|---|---|
| `preparePose` | 378 | 307 | 47 | 24 |
| `prepareAcceleration` | 153 | 115 | 18 | 20 |
| `prepareTwist` | 128 | 94 | 15 | 19 |
| `copyCovariance` (2) | 67 | 22 | 2 | 43 |
| `forceTwoD` | 26 | 25 | 1 | 0 |
| `imuCallback` | 103 | 66 | 27 | 10 |
| `poseCallback` | 88 | 49 | 15 | 24 |
| `twistCallback` | 75 | 37 | 15 | 23 |
| `odometryCallback` | 47 | 21 | 16 | 10 |
| `accelerationCallback` | 68 | 35 | 14 | 19 |
| `setPoseCallback` | 35 | 23 | 8 | 4 |
| `integrateMeasurements` | 100 | 38 | 4 | 58 |
| `differentiateMeasurements` | 24 | 22 | 2 | 0 |
| `periodicUpdate` | 152 | 86 | 22 | 44 |
| `getFilteredOdometryMessage`, `getFilteredAccelMessage` | 92 | 88 | 4 | 0 |
| `enqueueMeasurement`, `reset`, `validateFilterOutput`, `clearMeasurementQueue` | 63 | 43 | 12 | 8 |
| `lookupTransformSafe` | 53 | 27 | 12 | 14 |
| `quatToRPY`, `invertTF` | 15 | 15 | 0 | 0 |
| **logic functions together** | **1667** | **1113** | **234** | **320** |
| `loadParams` and `loadUpdateConfig` (to the constructor, the four input constructors and three helpers) | 907 | 138 | 102 | 667 |

So of the 1667 lines of the logic functions, 1113 (67 %) are kept unchanged and 234 (14 %) changed. Another 249 lines of
ros_filter.cpp are whole functions that are dropped (the constructor and destructor, `initialize`, `toggleFilterProcessingCallback`,
both `controlCallback`, the two service callbacks, `addDiagnostic`, `aggregateDiagnostics`, `saveFilterState`, `revertTo`,
`clearExpiredHistory`). The comparison of `loadParams` is low by nature: 667 of its lines are the per-topic diagnostics counters, the
control parameters, the services and the XML-RPC reading, which the TOML reads replace.

Why the changed lines changed (every one is one of these):

1. `msg->` to `msg.` and `const Msg::ConstPtr&` to `const Msg&`: the step gives `const Msg&` (guide section 5, row on `ConstPtr`). Most of the changed lines.
2. `ros::Time` to `hypha::Time`, `.toSec()` to `.seconds()`; the message stamp is converted once in `step` (`stampOf`) and passed as `stamp` (guide section 5). `msg->header.stamp` in a callback is `stamp`.
3. The members the preparation uses became `context.state`, `context.twoDMode`, `context.memory.*`, ... of `PreparationContext`; in the node `lastMessageTimes_` and its sisters are `memory_.*`. Names only.
4. `new Msg()` and `ConstPtr` copies became stack messages passed by reference (imu, odom, differential pose).
5. A diagnostic block (`std::stringstream` plus `addDiagnostic`) became one `HYPHA_LOG_WARN_THROTTLE` with the same text.
6. `lookupTransformSafe(tfBuffer_, ..., tfTimeout_, ...)` lost the buffer and timeout arguments; its callers pass the stamp.
7. `ROS_WARN_ONCE` became `HYPHA_LOG_WARN_WHEN(true, false, ...)`.
8. `RF_DEBUG(...)` (78 statements, 169 lines) is dropped: the debug stream is glue (`debug`, `debug_out_file`).
9. The smoothing and control parts of `integrateMeasurements` and `enqueueMeasurement` are dropped (scope).

`logic_changed = 11` in METRICS counts the lines whose behaviour is not the upstream behaviour for the same input: the identity
case of `lookupTransformSafe` comes first (6 lines, finding 6), and the frame check throws instead of logging (5 lines).

The only Hypha-forced restructure of the logic is the second: the order in `lookupTransformSafe`. The order of the functions,
the comments and the expressions of the preparation are otherwise upstream's.

## Transforms

`lookupTransformSafe` keeps upstream's two attempts: the transform at the message stamp (`Transforms::lookup`), then the latest one
(`lookupLatest`, with the warning "Using latest instead"). A lookup never waits, so upstream's third attempt, the wait of
`transform_timeout`, has no counterpart.

**A measurement whose transform is not there (both lookups fail) is dropped, not held.** `preparePose`, `prepareTwist` and
`prepareAcceleration` return false, the callback does not enqueue it and records its stamp in `lastMessageTimes_`, exactly as upstream
does when both its lookups fail (with `transform_timeout = 0`, the only value that behaves like a lookup that never waits). Why not
hold: the guide gives two options and no expiry rule for a held measurement, and a held measurement older than the state would be
fused later than upstream would have fused it, a behaviour the ROS node never had. Drop is the restrictive and the simple choice.
The missing rule is already finding 3 of the earlier report, so it is not reported again. Test: `EkfBus.AMeasurementWhoseTransformIsNotThereIsDroppedAndTheNextOneIsFused`
(an IMU in `imu_link` gives nothing, the static `base_link -> imu_link` arrives, the next sample is fused with the mounting yaw).

The `map -> odom` output needs `base_link -> odom` at the output stamp: the same function. When it is missing the node logs the
upstream error (throttled) and sends no transform; `EkfBus.TheMapToOdomTransformGoesOutWhenTheWorldFrameIsMap` has it.

Frame to itself: see finding 6.

## Silence

Upstream has one `sensor_timeout` that makes the filter predict forward when no measurement comes; it does not switch an input off
and no sample is ever refused for its age. The mapping:

- `sensor_timeout` stays a top-level key (logic: `integrateMeasurements` predicts when `lastUpdateDelta >= sensorTimeout`).
- Each input has its own `silence_ms`, chosen as about ten periods of its sensor, **not** `sensor_timeout`: `silence_ms` also refuses
  at capture a queued sample older than the limit (`age_rejections_total`), and a `sensor_timeout` of `1 / frequency` (33 ms) would
  refuse samples that upstream fuses.
- The response to a stale or never-arrived input is upstream's: it gives no sample, the other inputs go on, and the filter
  predicts forward by its `sensor_timeout` rule. The step has no branch for it; `~/state` is `DEGRADED` and the framework logs
  the change. Tests: `AStaleInputGivesNoSampleAndTheFilterPredictsForward`, `AStaleInputDoesNotStopTheOthers`,
  `EveryInputThatNeverArrivedSendsNothing` (step) and the same on the bus. **This response is not approved by the user** (open).
- What is duplicated: the idea of "how long may a source be silent" is written twice, once for the filter (`sensor_timeout`, one
  number) and once for each input (`silence_ms`). The values differ on purpose.
- With every input silent the output continues at `1 / sensor_timeout` (10 Hz for 0.1 s), because the state is predicted once per timeout
  (measured: 10 Hz after the inputs stopped).

## Stamps

Measurements are ordered by `header.stamp`: every callback queues the measurement into upstream's `measurementQueue_` (a priority
queue on the stamp), and `integrateMeasurements` takes those with a stamp not after the step time, oldest first; a later stamp waits for
a later step. What upstream does with an old sample, as read from the code (the brief's wording was "a sample older than the filter's state
is discarded unless history smoothing is on"):

- **Older than the previous sample of the same input: dropped** (`lastMessageTimes_`), with a warning, or the filter is reset when
  `reset_on_time_jump` is set and time is simulated. Kept, tested (`ASampleOlderThanThePreviousOneOfTheSameInputIsDropped`).
- **Older than the filter's state, from another input: not dropped.** `FilterBase::processMeasurement` (core, unchanged) corrects
  with it and does not predict backwards, and the time of the state does not move back. Kept, tested
  (`ASampleOlderThanTheStateFromAnotherInputIsCorrectedWithoutMovingTheStateBack`). With smoothing on, upstream would revert and
  replay; that part is not ported and the start is refused when `smooth_lagged_data` is true.
- A stamp in the future waits in the queue (`ASampleStampedAfterTheStepWaitsForALaterStep`).

The stamp of a sample is its `header.stamp`; `silence_ms` judges the send time (guide Step 2). A stamp that is no time
(`nsecs` of a second or more) drops the sample with a warning.

## Checklist (guide section 9)

- [ ] Logic files have no diff, except the edits of section 5. OPEN: the core files differ by 2 deleted lines in `ekf.cpp` (earlier report); the
  node's logic is in new files with 234 changed lines (the edits of section 5 and the glue of the brief's override) and 11 lines of changed
  behaviour: see "Logic and glue" and finding 6.
- [x] No file reformatted; the comments of kept logic are kept. Comments that went with glue: the `RF_DEBUG` texts, the history and
  control comments of `integrateMeasurements`, the diagnostics comments of `loadParams`. The text of the `RF_DEBUG` messages that said
  an input was ignored stayed as a comment in the empty branch (`imuCallback`).
- [x] Every test that existed and is in scope exists and passes: `test_filter_base.cpp` (unchanged), `test_ekf.cpp`
  (`EkfTest.Measurements`, no ROS needed beyond a parameter file for the node), the ten cases of
  `test_ekf_localization_node_interfaces.cpp`. Not ported, with the reason: `test_filter_base_diagnostics_timestamps.cpp` (diagnostics,
  #217); `test_ekf_localization_node_bag1.test`, `_bag2.test`, `_bag3.test`, `test_ekf_localization_nodelet_bag1.test` with
  `test_localization_node_bag_pose_tester.cpp` (they need `test1.bag`, `test2.bag`, `test3.bag`, a ROS master and a ROS
  node; bags not downloaded); the UKF and navsat tests (not in scope).
- [x] The step has tests for usable, stale and never-arrived inputs, positive and negative (`test_ekf_step.cpp`: `AUsableInputIsFusedAndTheStateIsSent`,
  `EveryInputThatNeverArrivedSendsNothing`, `AStaleInputGivesNoSampleAndTheFilterPredictsForward`, `AStaleInputDoesNotStopTheOthers`,
  `ASampleOfAnInputAtTheLimitIsUsableAndOnePastItIsStale`).
- [x] No ROS header, `ros::` name or catkin call remains: the grep below is empty.
- [x] Every topic comes from a port table; required topics have no code fallback.
- [x] Every tuning value comes from the TOML file, checked for range (`positive`, `finite`, `nonempty`, `range` for `per_step`).
- [x] Every input port has a `silence_ms` (`set_pose` has none: it is `advisory`, idle in normal use).
- [x] No input has an age limit besides `silence_ms`.
- [ ] The response to each missing or stale input is explicit and approved: explicit (see Silence), **not approved**.
- [x] `main` only calls `hypha::runNode`; a second argument exits 2 (`robot_localization_startup_secondargument`).
- [x] The logged snapshot shows the expected topics and period: `~/introspection` lists the 5 inputs of the production file, `/set_pose`,
  `/tf`, `/tf_static`, the outputs and the cycle with `period_nanos: 33333333`; its configuration rows carry the TOML values and the
  defaults (74 rows).
- [x] Step 7 was done on the bus (section below). Item 7 (comparison with the ROS node) is **not done** (OPEN).
- [x] A `hypha launch` unit (`config/ekf_localization_node.units.toml`) and the installed TOML (`install(DIRECTORY config/ ...)`) exist; the unit was not run through `hypha launch`.
- [ ] Every blocker, gap, defect and documentation fault is reported: findings below. No blocker. **OPEN** only for the comparison run.

Grep: `grep -rnE '#include <ros/|ros::|catkin' ports/robot_localization --include='*.h' --include='*.cpp' --include='*.hpp' --include='CMakeLists.txt'` is empty.

## Tests

`ctest` (12 tests): `robot_localization_filter_base_test` (upstream, unchanged), `robot_localization_ekf_test` (upstream `test_ekf.cpp`),
`robot_localization_interfaces_test` (10 cases), `robot_localization_step_test` (23 cases), `robot_localization_bus_test` (9 cases on
the bus), and seven start-up cases of the binary.

- `test_ekf.cpp` of upstream runs without ROS. It needs: a parameter file (the node reads its parameters in the constructor, so
  a `hypha::ConfigContext` on `test/ekf_localization_node_test.toml`), `hypha::Time` for `ros::Time`, and no `main` (the gtest main).
  The test body is unchanged.
- The interface tests: each input moves the estimate in the configured dimensions and no others (`config` of the input), with the
  values, rates (50 Hz, 20 Hz) and expectations of upstream, in simulated time, through `StepHarness`. They reset through the
  `set_pose` input (the upstream test called the service, #132). The two differential tests rely upstream on the filter having been initialised
  by the tests before them; each of the port's tests has its own node, so they initialise it first (`initializeAtOrigin`).
- Step tests (`test_ekf_step.cpp`): verdicts, the stamp rules above, 2D mode, `set_pose` (moves the state; an older measurement is
  ignored), the matrices and `initial_state` from the file, and eight refusals of the constructor (smoothing, equal frames, a
  non-positive `frequency`, an input without table, all-false `config`, a `config` of the wrong length, a matrix of the wrong length,
  `per_step` over 32).
- Bus tests (`test_ekf_bus.cpp`): odom + IMU give `odometry/filtered` at 30 Hz (45 steps in 1.5 s, 35 to 46 outputs counted);
  `/tf` carries `odom -> base_link` with the pose and the stamp of the state; `invert_tf`; `accel_filtered`;
  `world_frame = map` gives `map -> odom`; the transform rule; a stale input; no input; `set_pose` on the bus.
- Start-up (`startup_exit_code.cmake`): missing file, malformed file, an input with no table, a number as text, `smooth_lagged_data = true`
  and an unread key all exit 78; a second argument exits 2.
- Tests that need bag files, not downloaded and not ported: `test_ekf_localization_node_bag1.test`, `_bag2.test`, `_bag3.test`,
  `test_ekf_localization_nodelet_bag1.test` (with `test_localization_node_bag_pose_tester.cpp`); `test_ukf_*` and `test_navsat_*` out of scope.

## Step 7 on the bus

All runs `HYPHA_DOMAIN=port_robot_localization*`, with `hypha clean` before each start; the synthetic inputs are `build/robot_localization/ekf_synthetic_inputs`
(`test/synthetic_inputs.cpp`: `hypha` has no publish command).

1. Start: `build/robot_localization/ekf_localization_node ports/robot_localization/config/ekf_localization_node.toml` starts; the log
   names no unread key.
2. `hypha topic echo /ekf_localization_node/introspection`: the configuration rows are the TOML values (`frequency 30`, `sensor_timeout 0.1`
   with default 0.0333, `world_frame odom`, the ports and their topics, the cycle `period_nanos: 33333333`).
3. `hypha topic list`: `/ekf_localization_node/introspection`, `/ekf_localization_node/state` (the outputs have no traffic yet).
4. With no input: `~/state` is `1` (WAITING); nothing is sent on `/odometry/filtered`.
5. With the inputs (`test/performance.toml`, probe 50 Hz and 100 Hz): `~/state` `0` (INPUTS_USABLE), `hypha topic hz /odometry/filtered` 30.08 Hz.
6. The inputs stop: after their `silence_ms` `~/state` is `2` (DEGRADED), the log has `input 'imu0' (/perf/imu) is stale: ...`, and the output goes on at 10 Hz from prediction (the stamps advance 0.1 s, as `sensor_timeout`).
7. Comparison with the ROS node: **not done.**
8. Negative start checks (messages): file missing `configuration loading failed: InvalidArgument`; `odom9` listed without table `required parameter not set: ports.inputs.odom9.per_step`; `frequency = "30"` `parameter 'frequency' is set, but its value has another type`; `smooth_lagged_data = true` `not supported by this port`; `print_diagnostics = true` `unread parameter(s): print_diagnostics`; exit codes 78 and 2 are checked by the ctest cases.
9. A node started with default SIGINT handling and sent SIGINT ends with exit 0 (a background job of a shell ignores SIGINT: use SIGTERM there; exit 0 too).

## Performance

`ports/robot_localization/test/performance.sh 20`: node on `test/performance.toml` (30 Hz, `odom0` and `imu0`), synthetic odometry at
50 Hz and IMU at 100 Hz for 20 s, captures of 16.9 s. **Preliminary: load average 3.23 3.41 3.09 at the start, 3.47 3.44 3.11 at the end.**

| | |
|---|---|
| Input rates (`hypha topic echo -p`) | odom 50.00 Hz (846 samples), imu 100.00 Hz (1691 samples) |
| Output rate against `frequency` 30 | 30.00 Hz (508 messages in 16.90 s, `echo -p`); 30.06 Hz (`hypha topic hz --window 100`) |
| Input to output time | median 20.0 ms, p99 45.1 ms, worst seen 51.5 ms (2534 input samples; 3 of the last ones had no later output) |
| CPU of the node (`ps -o %cpu`, once a second) | median 0.3 %, max 0.3 % |
| Resident memory (`ps -o rss`) | 6544 KB median; 14032 KB in the first seconds, while the three `echo` captures ran, 6528 KB after |
| Samples lost or refused (`~/state`) | `/perf/odom`: dropped 0; `/perf/imu`: dropped 1 (the node log has a 60 ms callback warning in that run, on the loaded host); rejected 0, undecodable 0 |
| Steps | 690, `missed_periods 0`, `max_step_nanos` 551833 (0.55 ms), `overruns 0`, `output_drops 0`; the probe sent 1000 odom and 2000 imu, refused 0 |

How the input-to-output time was measured (no Hypha tool gives it: finding 11): for each input sample, its `header.stamp` (the sender's
host time when it was sent) from `echo -p` of `/perf/odom` and `/perf/imu`; the output that carries it is the first one whose `header.stamp`
(the time of the newest fused measurement) is not before it; the time is that output's send time (`%time` of `echo -p`) minus the input stamp. It
includes the wait for the next 30 Hz step (a sample waits 0 to 33 ms for it, 17 ms on average), so a median of 20 ms is mostly that wait.

The output rate follows `frequency`, not the inputs (50 and 100 Hz): upstream sends only when the stamp of the state advanced, and with
both inputs above 30 Hz every step has a new measurement. With no measurement it sends once per `sensor_timeout`.

## Out of scope (each with one comment in the code naming the issue or this report)

Services `set_pose`, `enable`, `toggle` (#132); diagnostics (#217); `smooth_lagged_data` (refused at start; the stamp rules above);
the control input; dynamic reconfigure (the EKF node has none); the UKF and `navsat_transform` (other nodes, not taken).

## Findings

[hypha GAP] Port tables cannot be enumerated, so an input count from configuration needs a list of names
Node:        ekf_localization_node; upstream `RosFilter<T>::loadParams`, src/ros_filter.cpp:1085-1091; ports/robot_localization/src/ros_filter.cpp (`inputNames`)
ROS 1 use:   `odom0`, `odom1`, ... are probed with `hasParam` until one is missing; the count is the data
hypha today: `hypha::ConfigView` (include/hypha/config.h) has `list(key)`, `required`, `optional`, `unreadKeys()` and `optionalArray<std::string>`; no walk over the tables under `[ports.inputs]`. cpp-api.md section 9, "Port tables"
Impact:      the smallest way: four optional arrays of names, `odom_inputs`, `imu_inputs`, `pose_inputs`, `twist_inputs`; every input is named twice in the file (once in its list, once as `[ports.inputs.<name>]`) and the kind of an input comes from the list it is in. Cost: 3 lines of code (`inputNames`), 1 line per kind in the TOML plus one name per input; a typo is caught both ways at start (a listed name without table: `required parameter not set: ports.inputs.odom9.per_step`; a table not listed: unread key, exit 78). Adding an input is two edits in one file, no recompile. The same finding was recorded for twist_mux (finding 4), where the names are in `main`.
Evidence:    `grep -n "tables\|keys" .sdk/include/hypha/config.h` finds no walk; `robot_localization_startup_notable` and `RosEkfRefusals.AnInputWithoutItsTableIsRefused`
Proposal:    `ConfigView::tables(key)` returning the names of the sub-tables, so the lists are not needed (issue #234)

[hypha DOCS] Guide Step 2 does not map a node that has a timer and queued inputs
Node:        ekf_localization_node; upstream `periodicUpdate` (src/ros_filter.cpp:1913) and `integrateMeasurements` (:597)
ROS 1 use:   a timer publishes the output at `frequency` and integrates a queue ordered by stamp across N subscriptions
hypha today: guide Step 2 gives rate cycles for timers and triggered cycles for callbacks that do work; a rate cycle with `Arrivals` ports is described in cpp-api.md section 5.4 ("Queued work") but the guide does not say that it is the target of this shape, nor that the stamp ordering across ports is the node's job
Impact:      chose a rate cycle with `Arrivals` inputs and kept the upstream stamp-ordered queue; decided from the docs of sections 5.4 and 6.5, not from the guide. It worked as described.
Evidence:    guide section 3, Step 2 table; cpp-api.md section 5.4 "Queued work, budget and overflow"; `EkfBus.AnOdometryAndAnImuInputGiveTheFilteredOdometry`
Proposal:    one row in Step 2 for "timer plus queued inputs"

[hypha DOCS] The transform hold has no expiry rule and no rule for a held sample older than the filter state
Node:        ekf_localization_node; upstream `RosFilterUtilities::lookupTransformSafe` (src/ros_filter_utilities.cpp:98) and `prepareTwist` (src/ros_filter.cpp:3123)
ROS 1 use:   `lookupTransform(target, source, stamp, tf_timeout)` waits up to `tf_timeout`; on failure the latest transform is used, and when that fails the measurement is ignored
hypha today: guide section 7 and cpp-api.md section 10.2 ("hold the message and try again in a later callback ... or drop it"): no hold time, no rule for a held message older than the newest measurement the filter integrated
Impact:      the port drops (restrictive and simple), which is what upstream does with `tf_timeout = 0`; a `transform_timeout` above 0 has no counterpart, and the key is refused as unread
Evidence:    `EkfBus.AMeasurementWhoseTransformIsNotThereIsDroppedAndTheNextOneIsFused`
Proposal:    a documented hold limit on `Transforms`, with the rule for a held stale sample

[hypha DOCS] ugly: the `angles` package is not in the SDK; its header had to be copied from the ROS source
Node:        ports/robot_localization/src/filter_utilities.cpp:36 (`#include <angles/angles.h>`), src/filter_base.cpp:379
ROS 1 use:   `angles::normalize_angle` from the ROS `angles` package (header only, BSD)
hypha today: guide section 5, row "A header-only library that ROS installs but that is not ROS API", says to copy the header and its licence; it does not say where it comes from
Impact:      `third_party/angles/angles/angles.h` is a copy of `github.com/ros/angles` (noetic-devel `d2f5e3c`, 1.9.14)
Evidence:    `find / -name 'angles.h'` finds only PCL's
Proposal:    a line in the guide saying where such headers come from, or a Hypha-provided angle helper

[hypha DOCS] `odomN_nodelay` (a TCP transport hint) has no counterpart in the migration map
Node:        upstream src/ros_filter.cpp:1149-1159 (`ros::TransportHints().tcpNoDelay`)
ROS 1 use:   a per-subscriber TCP option
hypha today: guide section 4 ("ROS 1 to hypha map") lists no transport option
Impact:      the key is not read; a parameter file that sets it is refused at start, as are `print_diagnostics`, `debug`, `publish_tf`, `history_length`, `tf_prefix` and `use_control` of the upstream YAML: an upstream parameter file cannot be used as it is
Evidence:    `robot_localization_startup_unreadkey` (exit 78, `unread parameter(s): print_diagnostics`)
Proposal:    a line in the map that a ROS transport hint has no counterpart and is dropped; the top-level `unused = [...]` list of cpp-api.md section 9 covers a vendored file, but the guide does not point to it for an upstream YAML

[hypha GAP] StepHarness cannot give a cycle's Transforms port its transforms, and a lookup in a harness step throws
Node:        src/ros_filter_utilities.cpp `lookupTransformSafe`; test/test_ekf_step.cpp
ROS 1 use:   every measurement is looked up from its sensor frame to `base_link` (or to the world frame); a unit test sets up the tf buffer
hypha today: `hypha/testing.h` has setters for `Latest` and `Arrivals` ports and `sent()` of outputs; nothing for `hypha::Transforms`. `Transforms::lookup` outside a started cycle throws `std::logic_error` (cycle_transforms.h `find`)
Impact:      a step test cannot test any measurement whose frame differs from its target frame (an IMU in `imu_link`, an odometry in `map`), and a node that calls the lookup always throws in the harness. ugly: `lookupTransformSafe` tests `targetFrame == sourceFrame` first and returns the identity, where upstream tries the lookup first and falls back to the identity; the result is the same (the identity), but the order is a logic change forced by the harness (counted in `logic_changed`). The frame-to-frame cases are tested on the bus.
Evidence:    scratch test: a step with an IMU message in frame `imu_link` throws `hypha: Transforms::lookup() outside a step`
Proposal:    `StepHarness::setTransform(...)` (or a transform buffer a test can fill), so that `Transforms` works in a harness step

[hypha GAP] StepHarness leaves optional outputs and inputs disabled, so `tf` and `accel_filtered` cannot be tested in a step
Node:        src/ros_filter.cpp `periodicUpdate` (`tf.enabled()`, `accel_filtered.enabled()`)
ROS 1 use:   `publish_tf` and `publish_acceleration` switch the outputs
hypha today: cpp-api.md section 5.4 says a harness enables an `optionalTopic` port when the test's file gives its table a non-empty `topic`; `Output::enabled()` is "true when start() bound a publisher" and stays false in a harness. The same finding was made for imu_filter_madgwick (reports/imu_filter_madgwick.md)
Impact:      the transform and acceleration outputs are only tested on the bus (4 of the 9 bus tests); a step with `tf.enabled()` in it sends nothing under the harness
Evidence:    a first version of `test_ekf_step.cpp` expected `harness->sent(node->tf)` to hold the transform: `sent.size()` was 0 while `odometry_filtered` had its message
Proposal:    as for the earlier finding: a way to declare an optional port enabled in a harness

[hypha DOCS] ugly: `perStep` is not the ROS `queue_size`, and a `per_step` above the policy depth is refused with the wrong exit code
Node:        ports/robot_localization/src/ros_filter.cpp (`perStepOf`); test/test_ekf_step.cpp (`APerStepAboveTheQueueOfTheTopicIsRefused`)
ROS 1 use:   `odomN_queue_size` (default 1): messages waiting for a callback that runs as each message arrives
hypha today: guide section 4 "Queue sizing": `perStep(n)` "is the ROS queue size of a node that processed every message"; Arrivals default 8; a `perStep` above the policy's `maxDepth` (32) "is refused when the port is constructed", at compile time when it can be, else by `std::invalid_argument`
Impact:      in a rate cycle the queue holds the samples of one period, so the number is the input rate over `frequency`, rounded up, not the ROS value (a 100 Hz IMU at 30 Hz needs at least 4; the template's `imu0_queue_size: 5` is not that by design). The key is required, no default. A value above 32 would throw `std::invalid_argument` (exit 70, which a supervisor restarts), so the key is range-checked 1 to 32 in the port: the 32 is written down a second time (a comment names it). A sample over the budget is dropped and counted (one imu sample in the 20 s performance run)
Evidence:    `robot_localization_step_test` `RosEkfRefusals.APerStepAboveTheQueueOfTheTopicIsRefused`; `~/state` `dropped: 1` in the performance run
Proposal:    make a `perStep` out of the policy range a `ConfigError` (exit 78), and say in section 4 that for a rate cycle `perStep` is a rate times a period

[hypha DOCS] ugly: the `tf2` types the logic uses beyond `LinearMath` are not covered by guide section 5
Node:        ports/robot_localization/third_party/tf2/transform_datatypes.h, inc/robot_localization/ros_filter_utilities.h (`tf2::fromMsg`, `tf2::toMsg`)
ROS 1 use:   `tf2::Stamped<tf2::Transform>`, `tf2::Transform`, `tf2::fromMsg` / `toMsg` of `tf2_geometry_msgs`
hypha today: guide section 5 names the `tf2/LinearMath` headers (copy them) and says to convert `tf2::convert` fields by hand. `tf2::Transform` is in `LinearMath/Transform.h` (copy, no edit); `tf2::Stamped` is in `tf2/transform_datatypes.h` and holds a `ros::Time`
Impact:      `transform_datatypes.h` was copied with 3 lines edited (`ros::Time` to `hypha::Time`); the three `fromMsg`/`toMsg` conversions the logic calls are written by hand in namespace `tf2` in `ros_filter_utilities.h`, so that the logic lines stay unchanged
Evidence:    `diff` of `third_party/tf2/transform_datatypes.h` against `.upstream/geometry2/tf2/include/tf2/transform_datatypes.h`
Proposal:    say in section 5 that `Stamped` and `Transform` belong to the copied set and what to do with the `ros::Time` member

[hypha GAP] A cycle step can neither clear its Transforms buffer nor drop the samples waiting in its inputs, so `reset()` is partial
Node:        src/ros_filter.cpp `RosEkf::reset`; upstream `reset` (src/ros_filter.cpp:160)
ROS 1 use:   `reset()` clears the tf buffer ("to avoid TF_OLD_DATA errors") and the global callback queue
hypha today: `Transforms` has `lookup`, `lookupLatest` and no clear (cycle_transforms.h); `Arrivals::samples()` is read-only
Impact:      after a reset on a time jump the buffer keeps its old transforms (a lookup at the new time finds the latest) and the samples that the same step still holds are processed after the reset. With simulated time a jump back restarts the process (`ClockRewound`, exit 75) before this happens; with `reset_on_time_jump` and a wall clock it is a gap
Evidence:    code reading; no test (the case needs a clock that steps back on a bus)
Proposal:    `Transforms::clear()`

[hypha GAP] No Hypha tool gives the time from an input sample to the output it causes
Node:        ekf_localization_node (performance step)
ROS 1 use:   -
hypha today: `hypha topic hz`, `bw`, `echo -p` (send time of each message, `%time`), `hypha top`, `~/state` (`max_step_nanos`)
Impact:      the number in the Performance section is derived from two `echo -p` captures and the header stamps the probe writes (method above), not read from a tool
Evidence:    `ports/robot_localization/test/performance.sh`
Proposal:    a per-cycle input-to-output time in `~/state`, or `hypha topic latency <in> <out>`

[hypha DOCS] `CycleNode::start()` does not call `setup()`, so a bus test of a node whose rate is set in `setup()` must call it
Node:        test/test_ekf_bus.cpp (`EkfBus::start`)
ROS 1 use:   -
hypha today: cpp-api.md section 5.4 lists the phases of `runNode` (*setup* then *cycle start*); the twist_mux bus test calls `start()` only, which works when the rate is `[cycle] rate_hz`
Impact:      the first run of the bus test failed with `cycle 'ekf_bus' is refused: it has neither a rate nor a trigger`; the fix is `ekf->setup(node)` before `ekf->start(node)`. The docs do not show the shape of an in-process test with `setup()`
Evidence:    `hypha: cycle 'ekf_bus': InvalidArgument: cycle 'ekf_bus' is refused: it has neither a rate nor a trigger`
Proposal:    one line in section 5.4 or the guide's Step 6 about it

[hypha DOCS] "A process has one parameter file" holds for the lifetime of a `ConfigContext`, not of the process
Node:        test/test_ekf_step.cpp (`ParameterFile`: tests with different files in one process)
ROS 1 use:   -
hypha today: cpp-api.md section 9: "a different file throws"; guide Step 6: "Only one [ConfigContext] exists at a time"
Impact:      none, but the test layout (one include-file per case, written to the temp directory) rests on a reading of the docs that had to be tried: after a `ConfigContext` is destroyed another one may load another file
Evidence:    `RosEkfParameters.*` and `RosEkfRefusals.*` pass in one process
Proposal:    say so in section 9

## Open items

1. The ROS comparison (Step 7 item 7) was not run; `scripts/compare-ros.sh` has no `compare/robot_localization` directory.
2. The response to a stale or never-arrived input (the filter predicts, `~/state` degrades) is upstream's, not approved by a user.
3. Behaviour changes for the user to confirm: frame names that are not unique, an input whose update variables are all false, a covariance matrix of the wrong length, and `config` of the wrong length are refused at start where upstream logged and went on; `per_step` and `silence_ms` are new required keys.
4. Not ported (out of scope): services, diagnostics, smoothing, the control input; tests that need bags (listed above); `reset()` is partial (finding 10).
5. Upstream's compiler warnings in the core files (unused `delta` and `predictionDelta`) stay: logic files.

## METRICS

`ports/robot_localization/METRICS`: `upstream_lines=6295` (`wc -l` of the core and node sources and headers: the six files of the node and the seven of the core; tests not counted, as before),
`glue_removed=1918` (upstream non-blank lines of `ros_filter.{cpp,h}`, `ros_filter_utilities.{cpp,h}`, `ros_filter_types.h` and `ekf_localization_node.cpp` (3953) that occur nowhere in the port's node files, compared as a multiset of stripped lines: 1916; plus the 2 lines of `ekf.cpp`),
`glue_added=3330` (`wc -l` of the new non-test sources and headers of the node (3104), the CMake lines added (81) and the TOML files (145): the kept logic is in it, as for twist_mux),
`logic_changed=11`, `agent_model=haiku+sonnet`.
