# velodyne_driver: port report

Upstream: ros-drivers/velodyne `master` at 29abd0e1 (see ports/velodyne_driver/UPSTREAM.md).
Built: `scripts/build.sh velodyne_driver` exits 0; 7 of 7 ctest cases pass.
Open: the diagnostics half of the driver (a GAP), the comparison with the ROS 1 node (no ROS on
this host), one bus check (shutdown with a silent sensor fails), and the deployment unit.

## Decisions

### Target

- `hypha::ApplicationNode` with one worker thread: `VelodyneDriver`
  (`src/driver/driver.cc`, started by `hypha::runNode` in `src/driver/velodyne_node.cc`).
  Rule: guide section 10.1, "its callbacks publish on more than one input, or it owns worker
  threads" gives an ApplicationNode. The node owns a worker thread because its work is a
  blocking read of the sensor (section 6: "a hardware driver that blocks runs on a thread the
  application owns"). It is not a CycleNode: no timer drives the work (the 0.2 s diagnostics
  timer is dropped), and no input port exists to trigger it.

### Upstream items, one line each

- Subscriptions: none.
- Publisher `velodyne_packets` (`velodyne_msgs/VelodyneScan`, queue 10, not latched) ->
  `hypha::Publisher<VelodyneScan> output_`, created in `setup()`; `[ports.outputs.velodyne_packets]`
  with `topic = "/velodyne_packets"`. The queue size has no counterpart (guide section 4).
- Timer `diag_timer_` (0.2 s, diagnostics update) -> dropped with the diagnostics (GAP 1).
- Services and actions: none. TF: no broadcaster or listener; the `tf_prefix` lookup of
  `frame_id` is dropped (see the parameters).
- Parameters, each read once from `config/velodyne_node.toml`:

| ROS 1 parameter (default)                                     | TOML key                   | Read as                                                                  |
| ------------------------------------------------------------- | -------------------------- | ------------------------------------------------------------------------ |
| `frame_id` ("velodyne")                                     | `frame_id`               | required; written in full, the tf prefix is not applied                  |
| `tf_prefix` (via tf)                                        | none                       | dropped: TOML carries the full frame id (guide section 3, names by hand) |
| `model` ("64E")                                             | `model`                  | required                                                                 |
| `rpm` (600.0)                                               | `rpm`                    | required, `positive()` (divides by 60)                                 |
| `npackets` (one revolution)                                 | `npackets`               | optional; left out, the revolution count is used                         |
| `timestamp_first_packet` (false)                            | `timestamp_first_packet` | required                                                                 |
| `pcap` ("")                                                 | `pcap`                   | required; "" reads the socket                                            |
| `cut_angle` (-0.01)                                         | `cut_angle`              | required                                                                 |
| `port` (2368)                                               | `port`                   | required, `range(1, 65535)`                                            |
| `time_offset` (0.0, dynamic reconfigure)                    | `time_offset`            | required, `range(-1.0, 1.0)` (the bounds of the upstream .cfg)         |
| `enabled` (true, dynamic reconfigure)                       | `enabled`                | required                                                                 |
| `device_ip` ("")                                            | `device_ip`              | required (read by `Input`)                                             |
| `gps_time` (false)                                          | `gps_time`               | required (read by `Input`)                                             |
| `read_once`, `read_fast`, `repeat_delay`, `pcap_time` | same keys                  | optional, read only by `InputPCAP` as upstream did                     |
| `diagnostic_frequency_tolerance` (0.1)                      | none                       | dropped with the diagnostics; a key of that name is refused as unread    |
| node name `velodyne_node`                                   | `[node].name`            | `runNode(..., "velodyne_node")` and the table agree                    |

- Dynamic reconfigure server and its callback: dropped by design (brief). `time_offset` and
  `enabled` were its values, and they are read once now.
- Logging: `ROS_*` -> `HYPHA_LOG_*`, module `velodyne_driver`.
- `ros::Time::now()` for stamps -> `hypha::now()` and `hypha::toRosTime`; the source time
  arithmetic is unchanged (section 4 and 5 of the guide).
- `ros::Rate` (replay pacing in `InputPCAP`) -> a deadline sleep on `std::chrono` (finding 3).
- `while (ros::ok()) { poll(); ros::spinOnce(); }` -> `readLoop()` on the worker thread, which
  stops when `stopping_` is set in the destructor, which joins the worker.
- `InputSocket` and `InputPCAP` are created in the constructor, as upstream does; they open a
  socket or a file and are not endpoints. The `NodeHandle` argument is gone; the reads are TOML
  reads. `InputPCAP` no longer takes `read_once`, `read_fast` and `repeat_delay` as arguments:
  no caller passed them, and they are read in the constructor.
- `diagnostics_`, `srv_` and `private_nh_` members: removed.

### Required or optional

Guide section 2.2 allows `optional` only when the fallback is safe in every deployment. The model,
the rotation rate, the port and the flags are deployment choices, so they are required. The
revolution count is derived, so it is optional with that derived value as fallback. The PCAP
options keep the upstream defaults and are read only in replay mode. The range checks are the
bounds of the upstream dynamic reconfigure (`time_offset`), a divisor (`rpm`), and the port number.

## Checklist (guide section 9, with section 10.1 applied)

- [X] Logic files have no diff, except the edits of section 5. Evidence: `diff` against the
  upstream copies. The bodies of `poll()`, `InputPCAP::getPacket()`, `InputSocket::getPacket()`,
  `rosTimeFromGpsTimestamp()` and `resolveHourAmbiguity()` differ only by section 4 and 5
  edits (`stamp.sec` -> `secs`, `ros::Time` -> `hypha_msgs::RosTime`, `ros::Time::now()` ->
  `hypha::toRosTime(hypha::now())`) and by ROS call sites (sleep, publish, log). `logic_changed=0`
  is from reading the diff, not from a tool.
- [X] No file was reformatted. Partly: no formatter ran, and whitespace-only lines were restored.
  Comments of removed glue were rewritten rather than kept: the dynamic reconfigure, diagnostics
  and tf prefix comments, and the ROS main loop comment (now a fact or a pointer to this report).
  The guide does not say what to do with them (finding 6).
- [ ] Every test that existed before exists and passes. Open: `node_diagnostics_test` of the
  three rostest files (hz 1.0 +/- 0.5 on `/diagnostics`) is not ported, because the topic is not
  published (finding 1). The other upstream cases in scope pass: `TimeConversion.BytesToTimestamp`,
  `pcap_node_hertz`, `pcap_32e_node_hertz`, `pcap_vlp16_node_hertz`.

- [N/A] The step has tests for usable, stale and never-arrived inputs: section 10.1 applies;
  no input port, no step.

- [X] No ROS header, `ros::` name or catkin call remains. Evidence: the Done-means grep is empty
  (below).
- [X] Every topic comes from `[ports.inputs.<name>]` or `[ports.outputs.<name>]`. The one output
  is `[ports.outputs.velodyne_packets]`; the node has no literal topic. The test observer
  subscribes to `/velodyne_packets` by literal name, as a separate probe.
- [X] Every tuning value comes from the TOML file, and the range checks are in place where the
  upstream bounds or the arithmetic need them (`rpm`, `port`, `time_offset`). `model` is not
  range-checked: an unknown model logs an error and keeps the upstream 2600 Hz default.

- [N/A] Every input port has a `silence_ms`; [N/A] no input has an age limit besides
  `silence_ms`. The socket's 1 s `poll()` timeout is a read timeout of upstream, not an age check.
- [N/A] The response to each missing or stale input is explicit and approved. There is no input
  port. Upstream's rule for a silent sensor is kept: it warns `poll() timeout` each second and
  publishes nothing.

- [X] `main` only calls `hypha::runNode`; a second argument stops the node with status 2
  (checked: `velodyne_node <toml> <toml>` exits 2 with the usage line).
- [X] The logged snapshot shows the expected topics and period. The manifest lists
  `/velodyne_packets` (velodyne_msgs/VelodyneScan), the configuration rows as TOML, and
  `npackets` 260; measured rate 9.64 to 9.88 Hz against 10 Hz.
- [X] Step 7 done on the bus; results recorded below (one check failed).
- [ ] A `hypha launch` unit and an installed TOML exist. The TOML is installed by CMake
  (`hypha-ports/velodyne_driver`). No `hypha launch` unit was written: the brief does not ask for
  deployment, and `master` has no launch file for the driver (its launch files are on the ROS 2
  branch).
- [X] Every blocker, gap, defect and documentation fault is reported below. No blocker is open.

## Step 7: bus results

Domain `port_velodyne_driver`. Replay of `synthetic_64E.pcap` (generated by the test, 10
packets, looped), parameter file `/private/tmp/claude-501/-Users-vitpe-git-Hypha-playground/5502caa5-091e-4ff1-a55a-a9603ef60a9b/scratchpad/velodyne_driver/node_pcap.toml` (the production
file with `pcap` set to that capture).

1. Start: the node joined the bus and logged `Velodyne HDL-64E rotating at 600 RPM`,
   `publishing 260 packets per scan`.
2. Manifest (`hypha topic echo /velodyne_node/introspection --count 1`): the configuration rows
   equal the TOML values, the publisher is `/velodyne_packets` (`velodyne_msgs/VelodyneScan`,
   not latched), no cycle rows. Saved to `/private/tmp/claude-501/-Users-vitpe-git-Hypha-playground/5502caa5-091e-4ff1-a55a-a9603ef60a9b/scratchpad/velodyne_driver/introspection.txt`.
3. `hypha topic list`: `/velodyne_packets`, `/velodyne_node/introspection`, `/velodyne_node/state`.
4. No input publisher: not applicable (no input port). Not run.
5. Input running: `hypha topic hz /velodyne_packets` gives an average of 9.84 to 9.88 Hz (run 1)
   and 9.64 to 9.74 Hz (run 2); expected 10 Hz. One scan (`hypha topic echo /velodyne_packets --count 1`) has `header.seq` set by hypha, `frame_id` "velodyne", `... (260 total)` packets,
   and packet stamps 0.38 ms apart (2600 packets per second). `~/state` reads `state: 0`
   (INPUTS_USABLE), which is vacuous here: the node has no inputs.
6. Stop input: not applicable (no inputs); DEGRADED not reached.
7. Comparison with the ROS 1 node: not done. There is no ROS 1 on this host and no golden data.
8. Negative start checks: a missing `[ports.outputs.velodyne_packets]` table exits 78 (`node failed in setup: hypha: ports.outputs.velodyne_packets failed: NotAvailable`); `rpm = "600.0"` exits
   78; a second argument exits 2. Extra: an unset `${VELODYNE_TEST_PCAP}` exits 78; an unread
   top-level key exits 78; an invalid `[log]` level exits 70 (finding 5).
9. Ctrl-C. Replay: SIGINT, default disposition, exit 0 after 0.13 s. Live socket with no sensor
   (production file): SIGINT, the run ends, the process still runs after 20 s, killed by the
   harness; the log holds 23 `Velodyne poll() timeout` warnings. FAILED (finding 2). My first
   attempts from the tool shell did not deliver SIGINT at all: the shell's children inherit it as
   ignored, and hypha keeps an ignored signal ignored (interface-specification.md, "Stop signals").
   That is not a defect and not reported.

Files: `/private/tmp/claude-501/-Users-vitpe-git-Hypha-playground/5502caa5-091e-4ff1-a55a-a9603ef60a9b/scratchpad/velodyne_driver/` (logs `node_run1.log`, `bus_run2.log`, `socket_silent.log`,
`stop_sigint_py.log`; `hz_run1.txt`, `bus2_hz.txt`, `bus2_scan_echo.txt`, `neg_*.out`).

## ctest

`scripts/build.sh velodyne_driver` (exit 0; no warnings):

```text
100% tests passed, 0 tests failed out of 7
Total Test time (real) =  21.85 sec
    1/7 time_test                          Passed    0.17 sec
    2/7 pcap_node_hertz                    Passed    7.48 sec
    3/7 pcap_32e_node_hertz                Passed    7.14 sec
    4/7 pcap_vlp16_node_hertz              Passed    7.18 sec
    5/7 velodyne_node_startup_missing      Passed    0.03 sec
    6/7 velodyne_node_startup_malformed    Passed    0.02 sec
    7/7 velodyne_node_startup_noports      Passed    0.03 sec
```

Done-means grep (`grep -rnE '#include <ros/|ros::|catkin' ports/velodyne_driver --include='*.h' --include='*.cpp' --include='*.hpp' --include='CMakeLists.txt'`): empty.

## Findings

```text
[hypha GAP] No diagnostics publisher: diagnostic_updater's /diagnostics and topic status have no hypha counterpart
Node:        ports/velodyne_driver/src/driver/driver.cc, setup of diagnostics (lines 147 and 148) and the tick after publish (lines 287 and 288); include/velodyne_driver/driver.h, the diagnostics member block
ROS 1 use:   diagnostic_updater::Updater with a TopicDiagnostic on velodyne_packets (frequency band from the packet rate, stamp status), updated by a 0.2 s ros::Timer, published on /diagnostics
hypha today: the SDK ships the message types (diagnostic_msgs, .sdk/share/hypha/msg/diagnostic_msgs) but no updater, no status helper and no publisher; cpp-api.md section 1 to 13 and the SDK headers have no diagnostics API
Impact:      no /diagnostics topic and no frequency or stamp status of velodyne_packets; the upstream node_diagnostics_test (hz 1.0 +/- 0.5 on /diagnostics) cannot pass and is open; by the brief no replacement was written
Evidence:    `hypha topic list` on the running node: no /diagnostics; `grep -rn -i diagnos .sdk/include/hypha` finds only the cycle output policy and error texts
Proposal:    a hypha helper that publishes diagnostic_msgs/DiagnosticArray at 1 Hz with per-topic frequency and stamp status, driven by the node's own timer

[hypha GAP] A worker blocked in its read cannot be stopped: after SIGINT the process keeps running on a live socket with no sensor data
Node:        ports/velodyne_driver/src/driver/driver.cc, poll() (two timeout loops "if (rc == 0) continue") and ~VelodyneDriver (join); src/lib/input.cc, InputSocket::getPacket (poll timeout returns 0)
ROS 1 use:   while (ros::ok()) { poll(); ros::spinOnce(); }: ros::ok() is read only between polls, so a silent sensor also holds the upstream loop inside poll (read from the code; ROS 1 not run here)
hypha today: runNode stops the run on SIGINT and SIGTERM (interface-specification.md, "Stop signals"); the ApplicationNode joins each thread it started in its destructor (cpp-api.md section 12.2; ros1-migration-guide.md section 10.6); nothing lets a worker blocked in application code see the stop, and no bounded join exists
Impact:      the run stops, but the process does not exit while the sensor is silent: the destructor waits forever. Only the supervisor's SIGKILL after 10 s ends it (tools.md, unit stop). A replayed capture stops in 0.13 s, because the worker returns after each scan. The port keeps the upstream logic (brief: no logic change).
Evidence:    live socket, production parameter file, no sender, child with default SIGINT: SIGINT after 4 s, still running after 20 s, killed; 23 `Velodyne poll() timeout` warnings in the log. Control, same binary and replay: SIGINT, exit 0 after 0.13 s.
Proposal:    either runNode bounds the wait for application threads after the run and then exits with a logged code, or the guide states that a worker must return from every blocking call within a bounded time once hypha::ok() is false, with a stop-aware wait for the worker

[hypha GAP] ugly: replay pacing is a hand-written deadline sleep; a worker thread has no pacing primitive in hypha
Node:        ports/velodyne_driver/src/lib/input.cc, InputPCAP::getPacket (the pacing block before memcpy); include/velodyne_driver/input.h (packet_period_, packet_due_)
ROS 1 use:   ros::Rate packet_rate_(packet_rate); packet_rate_.sleep() before each packet of the capture
hypha today: cpp-api.md section 3: "Pace periodic work with a cycle or Node::timer(); there is no blocking wait." The SDK headers have no sleep or rate helper. A timer runs on the run thread, which the reader cannot use.
Impact:      seven lines of std::chrono: sleep_until on a steady_clock deadline that does not burst after a stall. The standard library provides the sleep; the gap is that the docs say nothing about pacing a worker, and the guide's section 4 map has no row for ros::Rate.
Evidence:    replay rate 9.64 to 9.88 Hz for 10 Hz expected; packet stamps 0.38 ms apart in one scan (`hypha topic echo /velodyne_packets --count 1`)
Proposal:    a section 4 row for ros::Rate with the std::chrono pattern for a worker thread, or a hypha::Rate for application threads

[hypha GAP] ugly: no RosTime constructor from seconds or nanoseconds: a stamp takes two casts or two calls
Node:        include/velodyne_driver/time_conversion.hpp, rosTimeFromGpsTimestamp (the pcap header branch); src/lib/input.cc, InputSocket::getPacket (the averaged stamp) and InputPCAP::getPacket (the pcap stamp)
ROS 1 use:   ros::Time(sec, nsec) and ros::Time(double seconds) construct a stamp directly
hypha today: hypha_msgs::RosTime is an aggregate {secs, nsecs} (hypha_msgs/ros_time.h); hypha::toRosTime(Time) converts framework time (hypha/message_stamp.h); hypha::Time::fromSeconds(double) (cpp-api.md section 3). Braced initialisation refuses the narrowing from time_t and long, so the pcap stamp needs two static_cast<uint32_t>
Impact:      two casts in the pcap stamp; the averaged stamp is toRosTime(Time::fromSeconds(x)). Time::fromSeconds throws for NaN and toRosTime for a negative time; the worker's catch turns that into failRun. No test exercises either path.
Evidence:    the pcap and socket branches compile with these forms; time_test passes (BytesToTimestamp: seconds equal, nanoseconds within 1000)
Proposal:    hypha::toRosTime(uint32_t secs, uint32_t nsecs) and a double-seconds overload that returns the normalised RosTime

[hypha DEFECT] An invalid [log] table or node name fails node creation with exit 70, not 78
Node:        ports/velodyne_driver/config/velodyne_node.toml (the [log] level, [node] name); every node built with hypha::runNode (src/driver/velodyne_node.cc)
ROS 1 use:   none; this is the start-up configuration check
hypha today: ros1-migration-guide.md section 10.2 table: 78 for "the parameter file, a parameter or an endpoint policy is refused"; section 2.3 gives 78 only for hypha::ParameterError or hypha::ConfigError and 70 for any other exception. Node creation throws a std::runtime_error with InvalidArgument, which the table calls a refused parameter file
Impact:      a supervisor restarts the node under on-failure for an invalid log level or node name, for a configuration that no restart can fix
Evidence:    `velodyne_node <toml with level = "loud">`: exit 70, `node failed in node creation: hypha: node 'velodyne_node' creation failed: InvalidArgument`; the same with `name = "bad name"`: exit 70. Controls: unset `${VELODYNE_TEST_PCAP}`: exit 78 (configuration loading); unread top-level key: exit 78 (configuration check). Expected 78 for the two InvalidArgument cases, actual 70.
Proposal:    throw ConfigError from node creation for every parameter file refusal, so runNode maps it to 78; or state in section 10.2 that InvalidArgument at creation exits 70

[hypha DOCS] ros1-migration-guide section 2.1 keeps every comment, but does not say what to do with comments of glue that is removed
Node:        ports/velodyne_driver/include/velodyne_driver/driver.h (dynamic reconfigure and diagnostics comments); src/driver/driver.cc (dynamic reconfigure, diagnostics, tf prefix and the poll() diagnostics comment)
ROS 1 use:   comments such as "Callback for dynamic reconfigure", "initialize diagnostics", "notify diagnostics that a message has been published"
hypha today: section 2.1: "Keep every comment. When the line under a comment changes, keep the comment. Change its text only when it now states a false fact." Step 5 removes the ROS members and constructor glue without saying what becomes of their comments
Impact:      each such comment was rewritten to state the new fact or to point here; the section 9 box "No comment was removed" cannot be checked literally
Evidence:    `diff` of driver.h and driver.cc against the upstream copies: the comments that describe removed glue are changed, none is left describing code that no longer exists
Proposal:    state the rule: a comment of removed glue goes with it, or it is kept as a note that names the report entry

[hypha DOCS] The start-up warning on a growable payload gives no way to bound a scan whose size the node cannot state
Node:        ports/velodyne_driver/src/driver/driver.cc, setup() (advertise without options); the scan holds npackets packets, except with cut_angle set, where the scan ends at the angle
ROS 1 use:   ros::Publisher with queue 10; ROS allocates each message, with no size bound
hypha today: cpp-api.md section 4 and guide section 4: a variable-size message is growable unless maxPayloadDynamic(bytes) names its largest message. The start-up log says "has a growable payload; its later segments are not checked against /dev/shm, and an undersized /dev/shm can stop the process with SIGBUS". The docs do not say what to do when the largest message is not known
Impact:      the scan publisher stays growable; with cut_angle the packet count per scan is not fixed, so no maxPayloadDynamic is safe. The SIGBUS risk on an undersized /dev/shm was not measured.
Evidence:    the start-up log of the bus run (`/private/tmp/claude-501/-Users-vitpe-git-Hypha-playground/5502caa5-091e-4ff1-a55a-a9603ef60a9b/scratchpad/velodyne_driver/node_run1.log`), one line for /velodyne_packets and one each for the node's state and introspection
Proposal:    a sentence in section 4: when a message has no fixed maximum, the growable publisher is the supported mode, and the /dev/shm size to check

[hypha DOCS] The guide's map and section 3 do not say how a ROS tf_prefix is replaced; the port writes frame_id in full
Node:        ports/velodyne_driver/src/driver/driver.cc, constructor (frame_id); ports/velodyne_driver/config/velodyne_node.toml
ROS 1 use:   tf::getPrefixParam and tf::resolve: frame_id is prefixed with the tf_prefix parameter (or the global /tf_prefix) when one is set
hypha today: section 3 says to apply namespaces and remaps by hand and write the full result, for topics and names; section 4 has no row for tf_prefix; the docs do not mention a frame prefix
Impact:      the prefix mechanism disappears; a deployment that set tf_prefix must write the prefixed frame into the TOML. The default (no prefix) is unchanged.
Evidence:    `grep -rln tf_prefix ../Hypha/docs` finds nothing
Proposal:    a section 4 row: tf_prefix -> write the prefixed frame in the TOML (section 3 rule)

[hypha DOCS] ros1-migration-guide section 10.10 names startup_exit_code.cmake, which only the examples tree has; a port cannot reference it
Node:        ports/velodyne_driver/CMakeLists.txt (start-up tests); ports/velodyne_driver/tests/startup_exit_code.cmake
ROS 1 use:   none (test harness)
hypha today: section 10.10 item 2 says "startup_exit_code.cmake, registered for each case in the example's CMakeLists.txt with hypha_add_test". The file is in examples/sensor_pipeline and not in the installed SDK; ports must not reach into the Hypha tree
Impact:      the port wrote its own copy of the three start-up cases (exit 78); the copy is not the example's
Evidence:    `find .sdk -name 'startup_exit_code*'` finds nothing
Proposal:    install the helper with the SDK, for example as a hypha_add_startup_test() in hyphaTesting.cmake
```

## Not finished

- Finding 1 (diagnostics): not ported. Its test and its output are open.
- Step 7 item 7: no comparison with the ROS 1 node. Needs ROS 1 on the host.
- Step 7 item 9 for a live socket with no sensor: fails (finding 2). Replay passes.
- Logic paths with no test: `cut_angle` (cut mode), `timestamp_first_packet`, `gps_time`
  (`rosTimeFromGpsTimestamp` with a header is tested only for the no-header branch), `device_ip`,
  `read_once`, `repeat_delay`, `pcap_time`. Upstream tests none of them.
- `failRun()` from the worker's catch: written, not exercised.
- Deployment unit (`hypha launch`): not written.
- Not changed, by the brief: `dynamic_reconfigure` is gone (its two values are TOML keys now),
  and the logic of `poll()` is as upstream, including the no-stop-check in its timeout loops.
