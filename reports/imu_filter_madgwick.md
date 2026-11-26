# imu_filter_madgwick: port report

Upstream: `CCNYRoboticsLab/imu_tools`, branch `noetic`, commit `47f360fad88b33c7dcd7f4d631b4a570b187a9f4`
(`ports/imu_filter_madgwick/UPSTREAM.md`). Node in scope: `imu_filter_node` (class `ImuFilterRos`).

## Findings

[hypha GAP] ugly: a message synchroniser pairs only within one step, so an IMU message whose magnetometer message came in an earlier step is dropped
Node:        src/imu_filter_ros.cpp, ImuFilterRos::step() (pairing loop); replaces upstream ImuFilterRos() `sync_.reset(new Synchronizer(SyncPolicy(queue_size), ...))`
ROS 1 use:   message_filters ApproximateTime over /imu/data_raw and /imu/mag, queue 5: an IMU message waits for a magnetometer message and the policy emits the pair
hypha today: docs/ros1-migration-guide.md section 4 ("message_filters synchroniser | Arrivals ports; match header.stamp in the step") and Step 2. include/hypha/cycle_arrivals.h:124 documents samples() as "the usable messages that arrived for this step"; no older sample is kept.
Impact:      the only sanctioned pattern is the match in the step, so the port pairs each IMU message with the magnetometer sample of its own step (nearest stamp). With a magnetometer at half the IMU rate about half the IMU messages come out; ApproximateTime would hold and pair them. No hand-written queue is kept in the node: a queue would replace the missing feature. The synchroniser's pairing is an approximation of ApproximateTime (nearest stamp, no pivot rule).
Evidence:    Bus, port default config (both inputs live), counting subscriber on /imu/data for 7 s (scratchpad imu_count):
             magnetometer published in the same tick as each IMU message: 587 messages (no drop warnings).
             magnetometer at half rate (every second tick), 7 s: 300 messages; node log "No magnetometer message came in this step for an IMU message; it is dropped".
             IMU only (use_mag off, empty topic): 591 messages.
Proposal:    a hypha pattern or primitive for a sample that waits across steps, paired by header stamp (the guide has no row for it).

[hypha DOCS] A node that looks up the transform it broadcasts at the same stamp always misses it, so each held orientation message is sent one step late
Node:        src/imu_filter_ros.cpp, ImuFilterRos::sendOrientationFiltered() and publishOrientationFiltered(); the transform is sent by publishTransform() in the same step.
ROS 1 use:   tf2 lookupTransform(fixed_frame, imu frame, stamp, 0.1 s): the own broadcast is found after a short wait
hypha today: docs/cpp-api.md section 10.2 ("No lookup waits ... hold the message and try again in a later callback ..., or drop it"); docs/execution-model.md section 6.7 (the TF input of a step). Neither says that this node's own transform, sent in the step that looks it up, is not in that step's buffer.
Impact:      every orientation_filtered message is sent at the next step (held once, then sent). The lookup miss is logged at trace, so the default log stays quiet.
Evidence:    Magnetometer path, concurrent `hypha topic echo -p` of /tf, /imu/data and /imu/orientation_filtered for 3-4 s: the three stamps are equal (for example 1795720569441200000 on all three), and the row counts are equal (337, 337, 337 in the last run). The lag is in time, one step. IMU-only run before the trace change: the debug log had one "AfterBuffer" line per new message (599 for 600 IMU messages).
Proposal:    state the one-step lag in the TF section (cpp-api.md section 10.2), or admit the node's own transform to its step's buffer.

[hypha GAP] StepHarness leaves every optional port disabled, so the branches on enabled() cannot be unit-tested
Node:        test/imu_filter_ros_step_test.cpp; src/imu_filter_ros.cpp step() (mag.enabled()), imuMagCallback() (rpy_raw.enabled()), publishFilteredMsg() (rpy_filtered, orientation_filtered), publishTransform() (tf.enabled()).
ROS 1 use:   the parameters use_mag, publish_tf and publish_debug_topics: a subscriber or publisher exists or not
hypha today: docs/cpp-api.md section 5.4 ("Topic states of an input port": "Tell the two apart with enabled(), after start()"); include/hypha/cycle_input.h:121 ("False before start()"). StepHarness does not start the cycle.
Impact:      the magnetometer pairing and the debug and TF outputs have no unit test; they are checked on the bus only (Step 7).
Evidence:    Experiment: test TOML with `[ports.inputs.mag] topic = "/imu_filter_test/mag"` (instead of ""), rebuild, run imu_filter_ros_step_test: all 5 tests still pass, including AUsableImuMessageIsFilteredAndSent with one output. With the magnetometer branch taken and no magnetometer sample, that output would be 0, so the harness took the IMU-only branch. The test TOML was restored and the port rebuilt.
Proposal:    a way for a test to declare an optional port enabled, or a documented harness behaviour for enabled().

[hypha DOCS] Guide section 5 has no row for tf2::convert, a ROS tf2 header, so one logic line became four field copies
Node:        src/stateless_orientation.cpp:159-163 (upstream line 161: `tf2::convert(q.inverse(), orientation);`); upstream includes lines 27-28 (`tf2/convert.h`, `tf2_geometry_msgs/tf2_geometry_msgs.h`) removed.
ROS 1 use:   tf2::convert from tf2::Quaternion to geometry_msgs::Quaternion
hypha today: docs/ros1-migration-guide.md section 5, the one tf2 row, covers tf2/LinearMath only. The copy would need tf2/convert.h, which is not math: it uses ros::Time and ros::message_traits (`.upstream/geometry2/tf2/include/tf2/convert.h`, lines 61, 75, 116).
Impact:      the call became `const tf2::Quaternion inverse = q.inverse();` and four assignments x, y, z, w (same values, no helper). This is the one logic line changed beyond section 5 (METRICS logic_changed=1).
Evidence:    Step test and both gtest binaries pass (imu_filter_madgwick_test: 55 cases, all upstream, unchanged; stateless orientation cases included).
Proposal:    a section 5 row for tf2 conversions of its math types, or the conversion in the SDK.

[hypha DOCS] A step sends one message per Output by default; a step that sends two (held and new) needs perStep(2), which the guide's Output row does not mention
Node:        src/imu_filter_ros.h, orientation_filtered output (perStep(2)).
ROS 1 use:   a callback publishes once per message
hypha today: include/hypha/cycle_output.h (send(): "A step sends at most perStep() messages (default 1)"; past it the step fails); docs/cpp-api.md section 5.3 table (perStep(n) on Output); the guide's Output row (section 4 and Step 5) says only `send(message)`.
Impact:      one declaration with a bound that the guide does not name. The other outputs keep the default.
Evidence:    An early version of the step test, with two samples in one step, failed: `C++ exception with description "hypha: output exceeded its perStep() bound" thrown in the test body`. That test was removed: a triggered step holds one sample (samples() "holds alone"), so it was not a real case; the output bound itself was confirmed.
Proposal:    name perStep() in the Output row of the guide.

[hypha DOCS] The guide's time trap says a backward step restarts the node; a host wall-clock step does not, so the port keeps the upstream reset
Node:        src/imu_filter_ros.cpp, ImuFilterRos::checkTimeJump() and reset() (upstream checkTimeJump with time_jump_threshold).
ROS 1 use:   ros::Time::now() jumps back by more than time_jump_threshold: the filter is reset
hypha today: docs/ros1-migration-guide.md section 6 ("A backward seek ... ends the run with ClockRewound ... restarts"); docs/execution-model.md section 6.7 item 3 and section 11 ("A step of the host wall clock is not a rewind"). Host time: framework time is the wall clock, and its step does not end the run.
Impact:      on host time the reset is still needed and the port keeps it as logic. On simulated time the rewind restarts the process, so the reset is not reached there. The guide does not say which case applies.
Evidence:    Quoted docs above. Not exercised on the bus (no clock step was made).
Proposal:    add to the guide's trap: the restart rule is for simulated time only.

No DEFECT was found. Every finding above was checked with the commands or the tests listed.

## Decisions

Target: a triggered `hypha::CycleNode`. `setTrigger(imu_raw)` in `setup()`, no `[cycle]` rate.
Rule: Step 2 of the guide ("the one subscription whose callback computes and publishes": the IMU and magnetometer callbacks are one synchronised callback that publishes, so no input publishes alone) and section 4 ("message_filters synchroniser -> Arrivals ports; match header.stamp in the step"). Section 10.1 (ApplicationNode for callbacks that publish on more than one input) does not apply: only the synchronised pair publishes.

One line per upstream item:
- sub /imu/data_raw (sensor_msgs/Imu, queue 5, imuCallback or synchronised with mag) -> `imu_raw`, Arrivals, trigger; `[ports.inputs.imu_raw]` silence_ms = 1000 (no ROS limit existed: a choice to confirm).
- sub /imu/mag (MagneticField, queue 5, synchronised) -> `mag`, Arrivals, optionalTopic. The `use_mag` parameter is gone: an empty topic is off (guide section 3 Step 3).
- sub /tf, /tf_static (tf2_ros::TransformListener, tf_buffer_) -> `transforms`, hypha::Transforms (Step 2 row).
- pub /imu/data (imu_publisher_) -> `imu_filtered`, Output.
- pub /tf (tf2_ros::TransformBroadcaster) -> `tf`, Output<tf2_msgs::TFMessage>, optionalTopic (`publish_tf` gone; empty = off).
- pub /imu/rpy/filtered -> `rpy_filtered`, optionalTopic (`publish_debug_topics` gone; per topic).
- pub /imu/rpy/raw -> `rpy_raw`, optionalTopic (magnetometer path only).
- pub /imu/orientation_filtered (nh_private advertise) -> `orientation_filtered`, optionalTopic, perStep(2): the held and the new message (cpp-api.md section 10.2 hold rule).
- timer check_topics_timer_ (10 s "Still waiting for data") -> removed. `~/state` (WAITING) and the framework's warning "no publisher connected to topic ... after 5000 ms" (seen on the bus) cover it.
- dynamic_reconfigure (gain, zeta, mag_bias_x/y/z, orientation_stddev) -> read once from the TOML in the constructor, with the cfg ranges. The reconfigCallback body moved into the constructor (glue). By design: parameters are read once at start.
- parameters stateless, reverse_tf, fixed_frame, constant_dt, remove_gravity_vector, time_jump_threshold, yaw_offset, declination, world_frame -> TOML keys with the upstream defaults; the world_frame fallback to enu and the constant_dt < 0 clamp are kept as logic.
- boost::mutex mutex_ -> removed (no worker thread; callbacks of one cycle run on one thread).
- ros::Time now/stamp/durations -> hypha::now(), hypha::fromRosTime() (an empty result drops the message with a warning: a choice), hypha::Time differences, `!hypha::isSimTime()`.
- ROS_* logs -> HYPHA_LOG_* (format strings, same text).
- main -> one `hypha::runNode<ImuFilterRos>(argc, argv, "imu_filter_node")`; `[node].name = "imu_filter_node"`.
- Pairing: each IMU message with the magnetometer sample of the same step nearest in stamp; no sample in its step: dropped with a throttled warning (finding 1).
- Held orientation: one message, retried once at the next callback, then sent or dropped (cpp-api.md section 10.2).

## Guide section 9 checklist, with evidence

- [ ] Logic files have no diff, except the edits of section 5. Open: `src/stateless_orientation.cpp:159` changed beyond section 5 (finding 4). The node's edits follow section 5 rows (const reference for samples(), `->` to `.`, std::shared_ptr, stamp conversion, hypha::Time).
- [ ] No file was reformatted. No comment was removed. Open: the node sources were edited in place with no formatter. Comments removed with the ROS glue they sat above: "// **** register dynamic reconfigure", "// **** register publishers", "// **** register subscribers", "// Synchronize inputs. Topic subscriptions happen on demand in the connection callback.", "// **** ROS-related" (header). The comment on the destructor was rewritten (the callbacks are no longer stopped explicitly), and the lookup comment was extended.
- [x] Every test that existed before exists and passes. `scripts/build.sh imu_filter_madgwick`: `madgwick_test.cpp` and `stateless_orientation_test.cpp` unchanged (cmp), 55 cases run and pass (the upstream macros expand to 55).
- [ ] The step has tests for usable, stale and never-arrived inputs, positive and negative. Done for the IMU input: `AUsableImuMessageIsFilteredAndSent`, `AStaleImuSendsNothing`, `AnImuThatNeverArrivedSendsNothing`, plus negative `FreeFallBeforeTheFilterStartsSendsNothing` and `AStampThatIsNoTimeSendsNothing`. Open for the magnetometer input (finding 3): verdict tests cannot reach its branch.
- [x] No ROS header, `ros::` name or catkin call remains. `grep -rnE '#include <ros/|ros::|catkin' ports/imu_filter_madgwick --include='*.h' --include='*.cpp' --include='*.hpp' --include='CMakeLists.txt'` printed nothing (exit 1).
- [x] Every topic comes from `[ports.inputs.<name>]` or `[ports.outputs.<name>]`; no code fallback. Checked by grep for topic strings in src/ (none).
- [x] Every tuning value comes from the TOML file; ranges for gain, zeta, mag_bias and orientation_stddev (`hypha::constraints::range`); finiteness for constant_dt, yaw_offset, declination and time_jump_threshold (upstream clamps and fallbacks kept).
- [x] Every input port has a `silence_ms`: imu_raw 1000, mag 1000 (choices; see open approvals below).
- [x] No input has an age limit besides `silence_ms`. `time_jump_threshold` limits a clock step, not an input age; it stays (finding 6).
- [ ] The response to each missing or stale input is explicit and approved. Explicit: no output for a missing or stale IMU message (`hypha: cycle ... is stale`, and the step sends nothing; bus-verified), magnetometer-less IMU messages dropped (finding 1). Not approved: needs the user's decision on all of them and on silence_ms.
- [x] `main` only calls `hypha::runNode`.
- [x] The logged snapshot shows the expected topics and period. `~/introspection` on the bus lists /imu/data_raw, /imu/mag, /tf, /tf_static (inputs) and /imu/data, /tf (outputs); the cycle has `has_period: false` and `trigger: "/imu/data_raw"`, as designed.
- [ ] Step 7 was done on the bus, and its results are recorded. Done: steps 1-6, 8 and 9 (below). Open: step 7.7, the comparison with the ROS node: no ROS system here, so no golden comparison.
- [x] A `hypha launch` unit and an installed TOML exist. `launch/imu_filter_madgwick.units.toml` and `config/imu_filter_madgwick.toml` exist; `hypha param validate` says valid; `hypha launch up` ran the unit from the build tree under tmux (scratch units file) and `down` removed the session. Not installed to /opt/hypha.
- [x] Every blocker, gap, defect and documentation fault found is reported. No blocker is open: the findings are GAP, DOCS, and the "ugly:" in finding 1.

## Bus run (Step 7)

Domain `port_imu_filter_madgwick`. Peer publisher and counting subscriber in the scratchpad (not in the port).
1. Start with the TOML: `hypha topic list` shows `/imu_filter_node/introspection` and `/imu_filter_node/state`; `~/state` = 1 (WAITING); both inputs NEVER_ARRIVED (verdict 1) after 1 s; the framework warns "never arrived"; no `/imu/data` topic.
2. Manifest: configuration rows match the TOML (27 keys), subscribers `/imu/data_raw` and `/imu/mag` (queue depth 8, the default perStep), publishers `/imu/data` and `/tf` with output_cycle `imu_filter_node`.
3. Inputs live (IMU + magnetometer, 7 s, same-tick magnetometer): 587 messages on `/imu/data`; `/tf` carries `odom` -> `imu_link` with the IMU stamp; the IMU message keeps its stamp and frame.
4. Inputs stop: `~/state` = 2 (DEGRADED), both verdicts STALE (2), after silence_ms.
5. Start with the IMU only (`topic = ""` for mag) and debug topics on: `/imu/rpy/filtered`, `/imu/orientation_filtered` flow (one-step lag, finding 2). Magnetometer path with debug: `/imu/rpy/raw` flows.
6. Negative starts: missing `[ports.inputs.imu_raw]` exits 78 (`node failed in cycle start: ... input 'imu_raw': NotAvailable`); `gain = "0.1"` exits 78 (application construction, type error); a second argument exits 2 (usage line).
7. SIGINT (default disposition) exits 0 ("Destroying ImuFilter"). Note: a background job in a non-interactive shell inherits an ignored SIGINT; SIGTERM stops it in that case. An environment fact, not a Hypha finding.

Not run: the ROS comparison (step 7.7), `hypha record`/`play` of a recording, and any clock rewind.

## Test and build results

`scripts/build.sh imu_filter_madgwick`: exit 0, no compiler warnings.
```
1/2 Test #1: imu_filter_madgwick_test .........   Passed    0.05 sec
2/2 Test #2: imu_filter_ros_step_test .........   Passed    0.02 sec
100% tests passed, 0 tests failed out of 2
```

## METRICS

`upstream_lines=1394` (eight in-scope upstream files, listed in UPSTREAM.md), `glue_removed=257`, `glue_added=377`, `logic_changed=1`, `agent_model=haiku`.
Method (counts of `diff` output lines, computed with a short Python script over the pairs below):
- upstream_lines: `wc -l` of the eight upstream files (node and logic; the tests are kept and not counted).
- glue_removed: sum of `diff` `<` lines over the four changed pairs (node main 6, node header 59, node source 189, stateless source 3). Includes the section 5 token edits and the replaced lines, as the definition says.
- glue_added: `diff` `>` lines of those pairs (1 + 53 + 188 + 5 = 247) plus the lines of CMakeLists.txt (60), config TOML (59) and launch TOML (11). The six third-party LinearMath copies are not counted (verbatim copies).
- logic_changed: 1, the `tf2::convert` line (finding 4).

## Open approvals for the user

1. Silence limits of imu_raw and mag (1000 ms): chosen, no ROS value existed.
2. Missing or stale IMU: no output (guide section 2.3 rule for a missing input with no ROS rule).
3. Magnetometer: the same-step pairing and the drop of IMU messages without a same-step magnetometer sample (finding 1).
4. Held orientation message: one, retried once.
5. `use_mag`, `publish_tf` and `publish_debug_topics` replaced by empty topics.
6. Dropping of messages whose stamp is not a time (`nsecs` of one second or more).
