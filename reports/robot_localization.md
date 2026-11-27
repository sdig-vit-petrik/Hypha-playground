# robot_localization: port report

Status: PARTIAL. The filter core builds and its unit test passes. The node (`ekf_localization_node`,
`RosFilter<Ekf>`, 3354 lines of `ros_filter.cpp`) is not ported. Nothing runs on the bus, so there is no
Step 7 result and no Performance section. Open items are listed at the end.

## Environment facts

- `HYPHA_COMMIT` names `e92bcf7`. The docs were read from
  `/Users/vitpe/git/Hypha/.claude/worktrees/playground-integration` as the brief says, but that tree's HEAD is
  `b851f98`, and `git diff --stat e92bcf76 HEAD` lists 24 files (1251 insertions), among them
  `docs/ros1-migration-guide.md` (+42 lines). The SDK's headers were used for every API name; where the
  guide and the headers could differ, the guide was read at the worktree's HEAD.
- Upstream: `noetic-devel` at `9ef26a5`, version 2.7.7 (`ports/robot_localization/UPSTREAM.md`).
- Eigen 5.0.1 (Homebrew, `Eigen3Config.cmake`), Boost 1.92.0 (Homebrew, headers only), GTest 1.18.0 were found
  with `find_package`. Nothing was installed.
- `angles` (ROS package) is not installed. Its header was copied from the `ros/angles` source (see F4).
- `HYPHA_DOMAIN=port_robot_localization` was set for every build and test.

## Decisions

Target and layout (decided for the node; not yet written):

- **Target: `hypha::CycleNode`, a rate cycle at `frequency`** (rule: guide section 2, Step 2, "a node whose
  work runs from a timer becomes a rate cycle"). Upstream publishes `odometry/filtered` from its timer, whether or
  not a measurement arrived (`periodicUpdate`, ros_filter.cpp:1913), so a triggered cycle would publish at the
  wrong moments. The inputs are `Arrivals` ports (their callbacks do work for each message: they enqueue a
  measurement). Finding F2.
- **Ports built at run time**: the input count comes from a list of names, so the node takes the names from
  `main` as twist_mux does, or from a TOML array (Q2, finding F1).
- **Filter core: `robot_localization_core`**, a static library of `ekf.cpp`, `filter_base.cpp`,
  `filter_utilities.cpp`, built as is (logic unchanged). It is ROS-free except the angles include.

Per upstream item (what it becomes; "not yet" means not written):

| Upstream | Becomes |
|---|---|
| `ekf.cpp`, `filter_base.cpp`, `filter_utilities.cpp`, headers | `src/`, `inc/robot_localization/`, unchanged (ported) |
| `filter_utilities.cpp` `#include <angles/angles.h>` | copy of `angles.h` in `third_party/angles/` (F4) |
| `ekf.cpp` `#include <XmlRpcException.h>` (unused) | deleted (glue, 2 lines) |
| `filter_base.h` `boost::shared_ptr` | kept (logic type, guide section 5); `find_package(Boost)` |
| `odomN`, `imuN`, `poseN`, `twistN` subscriptions (`enqueueMeasurement`, queue `measurementQueue_`) | `Arrivals` ports of a rate cycle; the stamp-ordered queue is kept as logic. Not yet. |
| `odomN_queue_size` (default 1) | the `perStep(n)` of that port, read from the port's table. Not yet. |
| `periodicUpdate` timer, `frequency` | `rate_hz` under `[cycle]`. Not yet. |
| `odometry/filtered` publisher (queue 20) | `Output<nav_msgs::Odometry>`. Not yet. |
| `publish_tf` broadcaster (`odom` to `base_link`), `map` to `odom` | `Output<tf2_msgs::TFMessage>` on `/tf`. Not yet. |
| `tf_timeout` (`transform_timeout`), `tfBuffer_` / `tfListener_` | `hypha::Transforms` port of the cycle; no wait (Q4). Not yet. |
| `odomN_differential`, `_relative`, `_pose_use_child_frame`, `_nodelay` | the first three are port-table keys read in the constructor. `_nodelay` has no counterpart (F5 below, one line); it is not read, so a TOML that sets it refuses the start with an unread key. |
| `odomN_pose_rejection_threshold`, `_twist_rejection_threshold`, `poseN_rejection_threshold` | port-table keys, read in the constructor. Not yet. |
| `odomN_config`, `imuN_config`, `poseN_config`, `twistN_config` (15 booleans) | port-table keys, a TOML array of 15 booleans read with `requiredArray<bool, 15>`. Not yet. |
| `process_noise_covariance`, `initial_estimate_covariance` (15x15) | TOML arrays of 225 numbers, `requiredArray<double, 225>`. Not yet (Q3). |
| `two_d_mode`, `frequency`, `sensor_timeout`, `publish_tf`, `odom_frame`, `base_link_frame`, `map_frame`, `world_frame`, `tf_prefix`, `print_diagnostics`, `permit_corrected_publication`, `disabled_at_startup`, `initial_state`, `gravitational_acceleration`, `reset_on_time_jump`, `predict_to_current_time`, `transform_time_offset`, `invert_tf` | top-level keys, `hypha::config().required` / `optional`, range checks. Not yet. |
| `smooth_lagged_data`, `history_length`, `revertTo`, `saveFilterState` | not ported. `smooth_lagged_data = true` must refuse the start (fail restrictive), not be ignored. Not yet (Q1). |
| `use_control`, `control_config`, `stamped_control`, `acceleration_*`, `deceleration_*`, `publish_acceleration`, `accel/filtered` | out of scope (the brief names the acceleration control input). Not ported. |
| `set_pose` topic, `set_pose` service, `enable`, `toggle` services | the topic: port `setPoseCallback` as a `Latest` of `PoseWithCovarianceStamped` on `set_pose` (not yet). The three services: left unported, one comment each, naming issue #132. |
| `diagnostic_updater` (`freqDiag_`, `aggregateDiagnostics`) | not ported, one comment, issue #217. |
| `dynamic_reconfigure`-like parameter changes | none in the node (upstream reads once); nothing to port. |
| `tf_prefix` (`appendPrefix`) | the frame ids are written in full in the TOML (guide section 4: no prefix counterpart). `FilterUtilities::appendPrefix` stays in the core, called with the prefix read from TOML. Not yet. |

## Answers to the five probes

### 1. Target and timing

- The upstream node has one timer at `frequency` (`periodicUpdate`). In each tick it runs
  `integrateMeasurements(now)` over `measurementQueue_` (a priority queue ordered by stamp, ros_filter.cpp:597),
  then `differentiateMeasurements`, then publishes `odometry/filtered` (and `map->odom` if `map` is the world
  frame). Subscriber callbacks only enqueue (`enqueueMeasurement`, ros_filter.cpp:326). The output rate is the
  timer rate, not the input rate.
- The port chose a **rate cycle with `Arrivals` inputs**. Each step takes the samples of every input (up to
  `perStep`), orders them by their header stamp in the step, and integrates those with stamp not after `now`.
  Samples with a later stamp stay in `measurementQueue_` (kept as the upstream logic), so the queue is
  needed across steps. An `Arrivals` port gives samples to one step only, so the stamp order must be kept by the
  node, as upstream does.
- Measurements older than the filter state: upstream reverts the history when `smooth_lagged_data` is true
  (ros_filter.cpp:625-650). **Not ported.** With `smooth_lagged_data` false, upstream processes the late sample
  when its turn comes in the queue. That path has not been checked against the core yet.
- A rate cycle's `Arrivals` port that receives more samples than its `perStep` in one period drops the oldest
  and counts them (cpp-api.md section 5.4, "Queued work, budget and overflow"). Setting `perStep` to the
  upstream `queue_size` gives the ROS behaviour for a queue of that size (ROS also drops the oldest). The default
  of `queue_size` is 1 in upstream, so a port with the default keeps only the newest sample of each period.
  The rate must still be checked on the bus (not done).

### 2. Inputs from a list

- Upstream finds the inputs by probing `odom0`, `odom1`, ... with `hasParam` until one is missing
  (ros_filter.cpp:1085-1091). `imuN`, `poseN`, `twistN` work the same way.
- Hypha cannot enumerate port tables: `hypha::ConfigView` has `list(key)`, `required`, `optional`, `unreadKeys()`
  and no walk over the tables of `[ports.inputs]` (`include/hypha/config.h`). The names must come from code or
  from a list in the file. The port uses a list in the file: `odom_inputs = ["odom0"]` (a TOML array of strings
  read with `requiredArray<std::string>`), and each name is a table `[ports.inputs.odom0]`. This is one place
  of each name in the TOML. Finding F1.
- Each input's configuration becomes keys of its own table, read in the constructor with
  `hypha::config("ports.inputs.<name>")` before the ports bind (cpp-api.md section 9, "Port tables"):
  `differential`, `relative`, `pose_use_child_frame`, `pose_rejection_threshold`,
  `twist_rejection_threshold`, `queue_size` (as `perStep`), and the 15-element boolean vector `config`.
  `silence_ms` and `topic` are the framework's keys.
- `_nodelay` (a TCP transport hint) has no counterpart; not read, so the start refuses it as unread. The
  framework's own check does this (cpp-api section 9, "Unread keys").

### 3. Large parameter matrices

- Upstream reads a flat XML-RPC array of 225 numbers and fills the matrix row by row through `ostringstream`
  and `istringstream` (ros_filter.cpp:1646-1697). The comment says numbers written without a decimal point need
  this detour. It catches an XML-RPC exception and logs `ROS_ERROR`; a wrong length therefore falls back
  silently to the default matrix with only a log line.
- Hypha: `hypha::config().requiredArray<double, 225>("process_noise_covariance")` returns a `std::array`, and an
  integer in TOML reads as a floating-point value (cpp-api.md section 9, "Types"), so the string detour is not
  needed. A wrong length refuses the start (exit 78) instead of using the default. Not yet written.
- What the docs told me: cpp-api.md section 9 "Arrays of scalars" and guide section 10.8 give exactly this call.
  Nothing else was needed.

### 4. Transforms

- Upstream looks each sensor measurement up in `baseLinkFrameId_` with `lookupTransformSafe`
  (`ros_filter_utilities.cpp:98`): first at the message stamp with timeout `tf_timeout`, then at `ros::Time(0)`
  (the latest), and if both fail the measurement is ignored (`prepareTwist` returns `canTransform`,
  ros_filter.cpp:3123-3140). The `tf_timeout` wait is the only wait.
- Hypha: no lookup waits. The decision of the guide applies: the node holds the message until a later step
  finds the transform, or drops it. **Not implemented yet.** Its rule is not given by the guide (F3).
- Effect on the result against upstream: with `tf_timeout = 0` upstream drops a measurement whose exact and
  latest lookups both fail, in the same callback. A port that holds it until a later step applies the same
  measurement later, so the filter's result differs, and the difference grows with the hold time. With a
  nonzero `tf_timeout`, upstream waits and the Hypha port cannot. Both differences are to be measured on the bus.
- The `map -> odom` output needs `base_link -> odom` at the output stamp: a `Transforms` lookup in the step
  (cpp-api section 10.1). Not yet.

### 5. Silence

- Upstream has no per-input timeout. Its `sensor_timeout` decides only whether the filter predicts forward when
  no measurement arrives (`integrateMeasurements`, the `lastUpdateDelta >= sensorTimeout` branch). That is the
  filter's logic, so it stays as a key read by `required`. It does not switch an input off.
- Choice, not yet written: each input gets `silence_ms` from its rate (guide Step 2). Carry the `sensor_timeout`
  value to `silence_ms` (the guide's rule "carry the old timeout's value"), so the verdict `Stale` agrees with the
  filter's own predict rule. The value is then written twice in the TOML (once as `sensor_timeout`, once per
  input). Flagged as a duplicate; decide with the user.
- Consequence of a stale input: the step still runs; the filter predicts forward as upstream does. The guide
  requires an explicit response to a stale input: the port's verdict is read in the step and the response is
  the upstream one (predict, no correction). This needs the user's approval (guide section 7). Not yet.

## Checklist (guide section 9)

- [x] Logic files have no diff, except the edits of section 5. The core files differ from upstream by 2 deleted
  lines, the unused `XmlRpcException` include and the blank line before it. Evidence: `diff` against
  `.upstream/robot_localization/src/ekf.cpp`; `filter_base.cpp`, `filter_utilities.cpp`, and the headers are identical.
- [x] No file reformatted. No comment removed (the two deleted lines have no comment).
- [ ] Every test that existed before exists and passes. `test_filter_base.cpp` (unchanged) passes:
  `100% tests passed, 0 tests failed out of 1`. Not yet: `test_ekf.cpp` (it uses `RosEkf`, the node's
  `RosFilter<Ekf>`), `test_ekf_localization_node_interfaces.cpp`, `test_filter_base_diagnostics_timestamps.cpp`
  (rostest), and the bag tests.
- [ ] The step has tests for usable, stale and never-arrived inputs. Not yet (no step).
- [ ] No ROS header, `ros::` name or catkin call remains. The core is clean: the grep below returns nothing
  for `ports/robot_localization`. The `angles/angles.h` include (a ROS package header, copied) is the one
  remaining ROS-named include; F4.
- [ ] Every topic comes from a port table. Not yet (no node).
- [ ] Every tuning value comes from the TOML file, checked for range. Not yet.
- [ ] Every input port has a `silence_ms`. Not yet.
- [ ] No input has an age limit besides `silence_ms`. Not yet.
- [ ] The response to each missing or stale input is explicit and approved. Not yet; needs the user (section 7).
- [ ] `main` only calls `hypha::runNode`. Not yet.
- [ ] The logged snapshot shows the expected topics and period. Not yet.
- [ ] Step 7 was done on the bus. Not done.
- [ ] A `hypha launch` unit and an installed TOML file exist. Not yet.
- [ ] Every blocker, gap, defect and documentation fault is reported. Findings F1 to F5 are below. No defect
  was reproduced; no blocker is known for the core. The node has open design questions (F1 to F3).

Grep, run on the port: `grep -rnE '#include <ros/|ros::|catkin' ports/robot_localization --include='*.h' --include='*.cpp' --include='*.hpp' --include='CMakeLists.txt'` returns no line.

## Findings

[hypha GAP] Port tables cannot be enumerated, so an input count from configuration needs a list of names
Node:        ekf_localization_node (planned `main`); upstream `RosFilter<T>::loadParams`, src/ros_filter.cpp:1085-1091
ROS 1 use:   `odom0`, `odom1`, ... are probed with `hasParam` until one is missing; the count is the data
hypha today: `hypha::ConfigView` (include/hypha/config.h) has `list(key)`, `required`, `optional`, `unreadKeys()`;
             no walk over the keys or tables under `[ports.inputs]`. Port tables are named in code (cpp-api.md section 9, "Port tables").
Impact:      the names are given as a TOML array `odom_inputs = [...]` (or in `main`, as twist_mux does), and
             each name appears twice: once in that list and once as `[ports.inputs.<name>]`. The same finding
             was recorded for twist_mux (reports/twist_mux.md, finding 4).
Evidence:    `grep -n 'class ConfigView' -A60 .sdk/include/hypha/config.h` lists the methods above and no table walk.
Proposal:    a `ConfigView::tables(key)` or a `[ports.inputs]` enumeration, so that the list of names is not written twice.

[hypha DOCS] Guide Step 2 does not map a node that has a timer and queued inputs
Node:        ekf_localization_node; upstream `periodicUpdate` (src/ros_filter.cpp:1913) and `integrateMeasurements` (:597)
ROS 1 use:   a timer publishes the output at `frequency` and integrates a queue ordered by stamp across N subscriptions
hypha today: guide Step 2 gives rate cycles for timers and triggered cycles for callbacks that do work; a rate
             cycle with `Arrivals` ports is described in cpp-api.md section 5.4 ("Queued work") but the guide does not
             say that it is the target of this shape, nor that the stamp ordering across ports is the node's job
Impact:      chose a rate cycle with `Arrivals` inputs and kept the upstream stamp-ordered queue; decided from the
             docs of section 5.4 and 6.5, not from the guide
Evidence:    guide section 3, Step 2 table; cpp-api.md section 5.4 "Queued work, budget and overflow"
Proposal:    one row in Step 2 for "timer plus queued inputs"

[hypha DOCS] The transform hold has no expiry rule and no rule for a held sample older than the filter state
Node:        ekf_localization_node (planned); upstream `RosFilterUtilities::lookupTransformSafe` (src/ros_filter_utilities.cpp:98) and `prepareTwist` (src/ros_filter.cpp:3123)
ROS 1 use:   `lookupTransform(target, source, stamp, tf_timeout)` waits up to `tf_timeout`; on failure the latest transform is used
hypha today: guide section 7 and cpp-api.md section 10.2 ("No lookup waits ... hold the message and try again in a later
             callback ... or drops it"). They do not say for how long a message is held, or what a held message whose
             stamp is older than the newest measurement the filter integrated does
Impact:      the port cannot choose the hold time from the docs; the upstream `tf_timeout` is the only source. Not yet decided.
Evidence:    grep of cpp-api.md section 10.2 and guide section 7 for "hold", "expire", "older"; no rule found
Proposal:    a documented hold limit on `Transforms` (or the `tf` lookup in a cycle), with the rule for a held stale sample

[hypha DOCS] ugly: the `angles` package is not in the SDK; its header had to be copied from the ROS source
Node:        ports/robot_localization/src/filter_utilities.cpp:36 (`#include <angles/angles.h>`), src/filter_base.cpp:379 (`clampRotation`, wraps roll, pitch, yaw)
ROS 1 use:   `angles::normalize_angle` from the ROS `angles` package (header only, BSD)
hypha today: guide section 5, row "A header-only library that ROS installs but that is not ROS API", says to copy the header
             and its licence into the node. It says nothing about where the header comes from
Impact:      `third_party/angles/angles/angles.h` is a copy of `github.com/ros/angles` (noetic-devel `d2f5e3c`, 1.9.14).
             `find_package(angles)` finds nothing; the header is not in `.sdk/` or on the system
Evidence:    `find / -name 'angles.h'` finds only PCL's; the copy's include list is `<algorithm>`, `<cmath>`
Proposal:    a line in the guide saying where such headers come from, or a Hypha-provided `hypha::math` for the angle functions

[hypha DOCS] `odomN_nodelay` (a TCP transport hint) has no counterpart in the migration map
Node:        upstream src/ros_filter.cpp:1149-1159 (`ros::TransportHints().tcpNoDelay`)
ROS 1 use:   a per-subscriber TCP option
hypha today: guide section 4 ("ROS 1 to hypha map") lists no transport option; iceoryx2 shared memory is the transport
Impact:      the key is not read; a TOML that sets it refuses the start with an unread-key error (exit 78)
Evidence:    not yet reproduced on the bus; the rule is cpp-api.md section 9, "Unread keys"
Proposal:    a line in the map that a ROS transport hint has no counterpart and is dropped

## Open items (where the work stopped)

1. The node is not written: `ros_filter.cpp` (3354 lines), `ros_filter.h` (776), `ros_filter_utilities.*` (206+141),
   `ros_filter_types.h`, `ekf_localization_node.cpp`. The order the brief set: (1) the core and its test: DONE;
   (2) one odometry input and one IMU input producing `odometry/filtered`: NOT STARTED; (3) the transform output:
   NOT STARTED; (4) N inputs from the list: NOT STARTED; (5) the rest: NOT STARTED.
2. The brief's "the node with one odometry input and one IMU input" needs `preparePose` (about 440 lines),
   `prepareTwist` (about 150), `prepareAcceleration` (about 180) and `imuCallback` (about 115) in the node. None is
   copied yet.
3. No TOML, no node test, no interface test. `test_ekf.cpp` needs the node's `RosEkf`; it waits for item 2.
4. The rostest tests and the bag files: `test_ekf_localization_node_bag1..3.test`, `..._nodelet_bag1.test`,
   `test_localization_node_bag_pose_tester.cpp` and the `.bag` files in `test/` need ROS bags (not downloaded). They
   are out of reach without the bags and a ROS master.
5. `smooth_lagged_data` (`revertTo`, `saveFilterState`, `clearExpiredHistory`) is not ported. The start must refuse
   it when it is set to true.
6. The Performance section and the ROS comparison were not run: no node runs.
7. The compiler warnings of the core are upstream's: `delta` unused in `computeDynamicProcessNoiseCovariance`
   (filter_base.cpp:136) and `predictionDelta` unused in `prepareControl` (filter_base.cpp:351). They stay (logic files).
