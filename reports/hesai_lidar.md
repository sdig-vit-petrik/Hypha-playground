# hesai_lidar: port report

Upstream: HesaiLidar_ROS_2.0 master `3d54078`, vendor SDK `357ff14`, ROS 1 side only (`ports/hesai_lidar/UPSTREAM.md`).
Hypha: `e92bcf76a345` (`HYPHA_COMMIT`). Built and run in the builder container
`ghcr.io/sdig-vit-petrik/hypha-builder:7e0b6c31bec7-arm64` (GCC 15.2, OpenSSL 3.5.5) by
`scripts/in-container.sh hesai_lidar`: the vendor SDK does not build on macOS.

Status: the node is ported and runs on the bus. `scripts/in-container.sh hesai_lidar` from an empty
build directory ends with `100% tests passed, 0 tests failed out of 19`. Not finished: source type 3
(packets from a topic), more than one lidar in a process, the live-lidar path beyond "waits for its
lidar" (no hardware), the IMU, PTP and correction outputs on a bus (conversions are unit-tested), and
a comparison with the ROS 1 node (no ROS here). See "Not finished" at the end.

## Decisions

**Target: `hypha::ApplicationNode`, started by `hypha::runNode`.** Rule: guide section 10.1, "It owns
worker threads". The vendor SDK owns the driver's threads and calls the node back from one of them:
`HesaiLidarSdk::Start` starts `Run` on a `std::thread` (`hesai_lidar_sdk.hpp:210`), and `Run` (`:220`) calls
every callback (`MultiSend` `:116-135`, the others in `Run` up to `:337`). The node has no timer and no input, so there is no cycle
(guide section 10.1, rows 1 and 2, do not apply). `main` is one statement.

**The class** (`src/hesai_ros_driver_node.cpp`, one `HesaiDriverNode`) holds four things, each in one
place:

| Where | What |
|---|---|
| constructor | the parameters (bus not joined): `readDriverParam()` and four keys of the node |
| `setup()` | the seven publishers, one `advertise` each |
| `registerCallbacks()` and the `onX` methods | the SDK's callbacks, on the SDK's thread: convert the data (`ToRosMsg`) and `handOver` the message |
| `serve()` | the worker: the only user of the publishers once it runs |

The conversions (`src/to_ros_msg.cpp`) and the parameter reader (`src/read_driver_param.cpp`) are the
upstream logic files; the hand-over (`inc/hesai_lidar/handover.h`) and the service policies
(`inc/hesai_lidar/qos.h`) are new.

**Threads.** The SDK calls back on its `Run` thread; the node's worker publishes. `Handover<...>`
is the queue between them (section 10.6, "a bounded hand-over from a callback to a worker"). The
worker also calls `sdk_.Start()`, which waits for the first packet of a lidar: in `started()` it kept
the node from reporting `~/state` and from stopping (finding "section 10.6 ..."). The destructor
stops the queue, stops the SDK's init until `Start()` has returned, joins the worker, and the
SDK member (the last one) stops its own threads.

**Upstream items, one line each.**

| ROS 1 item (`source_driver_ros1.hpp` unless said) | Became |
|---|---|
| `pub_` `ros_send_point_cloud_topic`, `PointCloud2`, queue 10, `send_point_cloud_ros` (:129) | `Publisher<PointCloud2>`, `[ports.outputs.points]` = `/lidar_points`; bound `maxPayloadDynamic(cloud_max_bytes)`; policy `hesai_cloud` (depth 3). Off when the topic is empty |
| `imu_pub_` `ros_send_imu_topic`, `Imu`, queue 20, or 200 for a pcap or packet source (:133-137) | `Publisher<Imu>`, `[ports.outputs.imu]`; policy `hesai_imu`, `maxDepth = 200` for both (a policy is per type; guide 10.5) |
| `loss_pub_` `ros_send_packet_loss_topic`, `LossPacket`, queue 10 (:141) | `Publisher<LossPacket>`, `[ports.outputs.packet_loss]` |
| `ptp_pub_` `ros_send_ptp_topic`, `Ptp`, latched, lidar source only (:146) | `Publisher<Ptp>` with `latched`, `[ports.outputs.ptp]`; the callback is registered for source type 1 only, as upstream |
| `crt_pub_` `ros_send_correction_topic`, `UInt8MultiArray`, latched, lidar source only (:150) | `Publisher<UInt8MultiArray>` with `latched`, `[ports.outputs.correction]`; same rule |
| `pkt_pub_` `ros_send_packet_topic`, `UdpFrame`, `send_packet_ros` (:155) | `Publisher<UdpFrame>`, `[ports.outputs.packets]` |
| `every_pkt_pub_` `ros_send_every_packet_topic`, `UdpPacket` (:159) | `Publisher<UdpPacket>`, `[ports.outputs.every_packet]`; policy `hesai_packet`, depth 512 (a frame of 250 arrives at once from a pcap) |
| `pkt_sub_` `ros_recv_packet_topic`, queue 100, source type 3 (:163) and `crt_sub_` `ros_recv_correction_topic`, queue 10 (:166) | not ported: source type 3 is refused with exit 78 (below) |
| `SpinRos1` thread, `MultiThreadedSpinner(2)` (:170, source type 3 only) | none |
| main loop `while (!IsPlayEnded() && !sig_recv) sleep 100 us` (`hesai_ros_driver_node.cc:110`; `Start()` at :106) | the worker: `popFor(pcap_end_wait_s)`; when it times out and `IsPlayEnded()`, `hypha::requestStop()` |
| `IsPlayEnded()`: sleep 3 s, print, `system("rosnode kill rviz")` (`node_manager.cc:76-93`) | the 3 s are `pcap_end_wait_s` (idle time before the stop, so the last frames are published first); the print is a log line; `rosnode kill rviz` is dropped |
| timers, services, TF, dynamic reconfigure | none upstream (grep of `src/manager`, `node/`) |
| SIGINT handler `ros::shutdown()` (`hesai_ros_driver_node.cc:48-53`) | `runNode` handles SIGINT and SIGTERM |
| `ros::init`, `NodeHandle`, `advertise`, `ros::package::getPath`, `config_path` private parameter | `runNode`, `Node::advertise`, `argv[1]` is the parameter file |
| `NodeManager` over `lidar:` (a YAML list of drivers, `node_manager.cc:35-40`) | one node is one lidar: a second lidar is a second process with its own TOML and `[node].name` (guide section 3, Step 8) |
| `SourceDriver::Init` failure: print and `exit(-1)` (:202-203) | `ConfigError`, exit 78 (the `Init` of the SDK only fails when it cannot allocate) |
| init that fails inside the SDK thread (pcap not found): `Start()` returned and the node idled forever | `failRun`, exit 70 (the supervisor restarts it) |
| `printf` of the frame line and of the 2038 notices | `HYPHA_LOG_INFO`, `HYPHA_LOG_WARN`; the frame line is what the latency measurement uses |

**Parameters.** `config/config.yaml` is `config/hesai_lidar.toml`; each `YamlRead` is one
`optional<T>(key, upstream default)` in `read_driver_param.cpp`, in upstream's order, so a key the
file leaves out has the value it had upstream. The blocks of the sources that are not chosen
(`lidar_udp_type`, `pcap_type`, `serial_type`) are `ignore()`d (a "not read on purpose" line in the
manifest). The driver's keys are top-level; the source blocks are tables with their upstream names.

| ROS 1 | TOML |
|---|---|
| `driver.source_type` | `source_type`, required, 1, 2 or 4 (`range(1, 4)`); 3 is refused with `ConfigError` |
| `driver.lidar_udp_type.*` (18 keys), `pcap_type.*` (6), `serial_type.*` (5) | the same names in `[lidar_udp_type]`, `[pcap_type]`, `[serial_type]` |
| 23 other keys of `driver` (`use_gpu`, `thread_num`, `x` ... `yaw`, `fov_*`, `frame_frequency`, ...) | the same names, top level |
| `ros.ros_frame_id` | `frame_id` |
| `ros.ros_send_*_topic` and `send_*_ros` | `[ports.outputs.<points, imu, packet_loss, packets, every_packet, ptp, correction>]`: one table each, `topic = ""` is off. The three `send_*_ros` flags and the `NULL_TOPIC` placeholder are the same fact and are not repeated |
| `ros.ros_recv_*_topic` | not ported (source type 3) |
| (new) `handover_depth` | required, 1 to 1024: messages of each kind the queue holds |
| (new) `cloud_max_bytes` | required, the largest cloud in serialized bytes |
| (new) `pcap_end_wait_s` | optional, 3 (the upstream literal) |

Values are not range checked beyond these four and `source_type`: upstream did not, and an invented
range would change what the SDK accepts (open box in the checklist).

**Time.** `ros::Time().fromSec(t)` (:312, 325, 340, 385) is `hypha::toRosTime(hypha::Time::fromSeconds(t))`
(finding "Time::fromSeconds"). The 2038 guard (`sec <= INT32_MAX`) is kept as upstream wrote it: a
stamp after it stays zero and a warning is logged. It is also what keeps `toRosTime` from throwing on
the SDK's thread; `UdpPacket::stamp` upstream has no guard and none was added.

**Point cloud.** 26 bytes a point (x, y, z, intensity as float32, ring as uint16, timestamp as
float64 at offsets 0, 4, 8, 12, 16, 18), as `addPointField` laid them out upstream
(`sensor_msgs` of Hypha has no such helper: finding "ugly: the cloud's fields...").

**Policies** (`qos.h`, included by every node that touches these types): `hesai_cloud` (1 publisher,
2 subscribers, `maxDepth` 3; the largest cloud is the publisher's `maxPayloadDynamic`), `hesai_imu`
(depth 200), `hesai_packet` (depth 512). The packet policy was found by a failing test: a burst of
250 messages at the default depth 32 reached the test's subscriber as 405 of 1499 packets.

**Not ported, said once.** Source type 3; `Firetime` (`ToRosMsg(const double*)` has no caller
upstream, and its `.msg` is only copied); the fault-message callback (the SDK has it, the ROS 1 node
never registers it); several lidars in one process.

## Checklist (guide section 9; for an `ApplicationNode` the step, `silence_ms` and verdict items do not apply, section 10)

- [ ] Logic files have no diff except the edits of section 5. Open: `to_ros_msg.cpp` keeps the
  upstream expressions, order and comments, but the cloud body differs beyond section 5, because
  `addPointField` and `PointCloud2Iterator` are not in Hypha's `sensor_msgs`: the field table and
  the point loop are written by hand (finding "ugly: the cloud's fields"). Other edits: `printf` to
  `HYPHA_LOG_*`, `ros::Time().fromSec` to `toRosTime`, `frame_id_` to a parameter, `boost::`
  nowhere. `ToRosMsg(const double*)` (no caller upstream) and the commented-out `From_g_To_ms2`
  block are not carried over (the brief: no commented-out and no dead code).
- [x] No file reformatted, no comment removed that stays valid. Evidence: the comments left out
  belong to glue that is gone (`BOOST_BIND_GLOBAL_PLACEHOLDERS`, "you can chose [!demo_ptr->IsPlayEnded()] or [1]...",
  the YAML `uint8_t` note, `// ros_msg.header.seq = s;`, the commented `From_g_To_ms2`). The
  upstream comments on the callbacks are on the `onX` methods; those of the ToRosMsg declarations are in `to_ros_msg.h`.
- [x] Every test that existed before exists and passes. Upstream has none (UPSTREAM.md:
  `grep -rln 'gtest\|rostest\|add_rostest' ...` prints no file); the SDK's `test/test.cc` and `test/multi_test.cc` are sample programs.
  The 19 tests below are new.
- [ ] The step has tests for usable, stale and never-arrived inputs. Not applicable: no step and no
  input (section 10). In their place: the 10 node tests on the bus, the 11 conversion tests, the 9 hand-over tests, the 6 start-up cases.
- [x] No ROS header, `ros::` name or catkin call remains. Evidence:
  `grep -rnE '#include <ros/|ros::|catkin' ports/hesai_lidar --include='*.h' --include='*.cpp' --include='*.hpp' --include='CMakeLists.txt'` printed nothing (exit 1).
- [x] Every topic comes from `[ports.outputs.<name>]`; no code fallback. Evidence: seven
  `advertise("<port>", optionalTopic, ...)`; `test/pcap_node.toml` and `config/hesai_lidar.toml` set each table.
- [ ] Every tuning value comes from the TOML; each is range checked. Open on the second half: the node's own
  four keys and `source_type` are checked (`startup_badvalue`, `startup_unsupported`: exit 78); the
  driver's values (azimuth, fov, frame frequency, thread number, ports) are not, as upstream (the SDK clamps `thread_num`, `lidar.h:SetThreadNum`).
  The first half holds, with one literal left in the code: the 1 s period of the throttled warnings.
- [x] Every input port has `silence_ms`: not applicable, no input port.
- [x] No input has an age limit besides `silence_ms`: not applicable.
- [x] The response to a missing or stale input is explicit: not applicable. The one input is the lidar:
  a source with no packets leaves the node waiting, reporting `~/state`, and stoppable
  (`ALiveSourceWaitingForItsLidarReportsItsStateAndEndsOnInterrupt`). With `recv_point_cloud_timeout` the SDK gives up and the run fails (70).
- [x] `main` only calls `hypha::runNode`; a second argument stops the node with status 2. Evidence: run once by hand,
  `hesai_ros_driver_node a.toml b.toml` printed `usage: hesai_ros_driver_node [parameter_file]` and exited 2.
- [x] The logged snapshot shows the expected topics and period. Evidence: `hypha topic echo /hesai_ros_driver_node/introspection --count 1`
  lists 44 configuration rows (the three unselected source blocks as `SOURCE_IGNORED`, `pcap_play_synchronization` true against its default false), and the publishers `/lidar_points` (`sensor_msgs/PointCloud2`)
  and `/lidar_packets_loss`; `hypha topic list` shows both topics and the node's `state` and `introspection`. There is no period: no timer.
- [ ] Step 7 was done on the bus, and its results are recorded. Partly. 1 start with the TOML, 2 manifest (above),
  3 `topic list` (above), 5 `hypha topic hz /lidar_points`: 9.88 Hz against the sensor's 10 (Performance), 8 negative start
  checks (exit 78 for a missing, a malformed, an unread-key, an out-of-range and a source-3 file; exit 70 for a pcap that does not exist; exit 2
  for two arguments), 9 Ctrl-C ends the run with status 0 (`InterruptEndsTheNodeWhileItPlays`). Not done: 4 and 6 (no input publisher to
  start or stop: the input is the SDK's source), 7 the comparison with the ROS 1 node's output (no ROS 1 here, so no golden output; `replay_check.sh` is for a recorded bus input and this node has none).
- [x] A `hypha launch` unit and an installed TOML file exist. Evidence: `launch/hesai_lidar_units.toml`; `cmake --install` of the build put
  `bin/hesai_ros_driver_node`, `share/hypha-ports/hesai_lidar/hesai_lidar.toml` and `.../hesai_lidar_units.toml` under the prefix. `hypha launch` itself was not started.
- [x] Every blocker, gap, defect and documentation fault found is reported below; no blocker is open.

## Tests

All 19 run in the builder container, each in its own bus domain (`hypha_add_test`). The node tests run the
node as a process on the synthetic capture and receive from it on the bus.

**The capture is synthetic.** `test/make_xt32_pcap.py` writes it: one lidar model, the Hesai PandarXT-32
(protocol 6.1, packet layout from `libhesai/UdpProtocol/udp_protocol_v6_1.h` and `udp6_1_parser.h`), 6 frames of
250 packets of 1080 bytes = 1500 packets, 1.7 MB (the 100 frame capture of the performance run is 28 MB, generated in the container, not downloaded). Every
number in it is a formula the test computes again (distance, reflectivity, azimuth, packet time, sequence number: docstring of the script). The angle and firetime
correction files are the SDK's own for that model, two files of 33 and 355 bytes copied into `test/data`. No capture of a real lidar was
available: the upstream repository and the SDK contain none, only correction files.
The SDK builds 5 clouds from the 6 frames: the first has 249 packets (it keeps the first packet to find the model), the sixth is never complete.

| Test (ctest name) | What it shows |
|---|---|
| `hesai_driver_EveryCloudOfTheCaptureArrivesWithItsSizeAndStamp` | 5 clouds; width 63744, then 64000; `point_step` 26; stamps as made (first 1700000000.0004 s, then +0.1 s); exit 0; no sequence missing at the subscriber; the node logs `hand-over: 0 messages dropped` |
| `hesai_driver_TheCloudHasTheSixFieldsOfTheUpstreamNode` | field names, offsets, datatypes |
| `hesai_driver_EveryPointOfAFullCloudIsWhatTheCaptureSays` | all 64000 points of the third cloud: ring, intensity, range to 2 mm, timestamp to 1 us |
| `hesai_driver_ACaptureWithoutGapsReportsNoPacketLoss` / `SkippedSequenceNumbersAreReportedAsLostPackets` | one `LossPacket` per cloud; 0 lost, and 3 lost when the file skips 3 sequence numbers |
| `hesai_driver_TheRawPacketsAreSentWhenTheirTopicsAreSet` | `UdpFrame` per frame (249 or 250 packets of 1080 bytes) and 1499 `UdpPacket` |
| `hesai_driver_ACloudAboveItsBoundIsRefusedAndTheNodeRunsOn` | `cloud_max_bytes` too small: the publish fails, the log says `/lidar_points not sent: TooLarge`, exit 0 |
| `hesai_driver_EveryCloudOfAFastPlayIsReceivedOrCounted` | unsynchronised play, depth 2: received + lost at the subscriber + dropped by the hand-over = clouds made (99 of 99 received in the performance run) |
| `hesai_driver_InterruptEndsTheNodeWhileItPlays` | SIGINT during a looped play: exit 0 |
| `hesai_driver_ALiveSourceWaitingForItsLidarReportsItsStateAndEndsOnInterrupt` | source type 1 with no lidar: `~/state` arrives, SIGINT ends the node with 0 (it failed under CPU load before the destructor repeated `StopInit`; 15 of 15 and a full run under 24 busy loops pass after) |
| `hesai_handover_test` (9 cases) | order across kinds, depth per kind, the drop and its count, a burst of one kind keeps the other, timeout, stop and drain, a push from another thread, zero depth refused |
| `hesai_conversion_test` (11 cases) | each field of each message; the 2038 notice leaves the stamp zero (cloud, Imu, UdpFrame) |
| `hesai_messages_test` (5 cases) | the generated message types |
| `hesai_ros_driver_node_startup_{missing,malformed,unsupported,badvalue,unread}` | exit 78 |
| `hesai_ros_driver_node_startup_nopcap` | exit 70 |

Exact summary of the last run (clean build directory, the container, `scripts/in-container.sh hesai_lidar`):
`100% tests passed, 0 tests failed out of 19`, `Total Test time (real) = 18.83 sec`. The IMU, PTP and
correction outputs are exercised only through their conversions (the generated model has no IMU, and PTP and correction need the PTC connection of a lidar).

## Performance

Command: `scripts/in-container.sh hesai_lidar bash /repo/ports/hesai_lidar/test/performance.sh 30`
(the script is `ports/hesai_lidar/test/performance.sh`; results of the run it prints below).

**Input.** The 100 frame capture (28.5 MB, generated) played in a loop at the sensor's rate: 10 Hz, 250 packets of 1080 bytes a frame, i.e. 2500
packets and 0.64 million points a second, 64000 points a frame.
**Frame.** `hypha topic bw /lidar_points`: mean size 1,664,156 bytes (64000 x 26 + 156 for the header and the field table), 16.4 MB/s.
**Load.** The host (macOS) load average was 61.25 / 32.56 / 21.38 just before the run and 26.5 after, in a Docker VM of 10 CPUs (load average inside it at the start: 10.57), with other agents' work running:
**every number is preliminary.** An earlier run of the same script at a host load of 4.9 gave the same figures within a few percent.

| Number | Value | Tool |
|---|---|---|
| input rate | 312 clouds made by the SDK in the 31 s sampled = 10.06 Hz (the log's `raw frame:` lines) | node log |
| output rate | `average rate: 9.884 Hz` (last window of 50); `window: 50 messages, 5.0s` = 10.0 Hz | `hypha topic hz /lidar_points --window 50`, `hypha topic bw` |
| clouds lost | none: `hand-over: 0 messages dropped`; no sequence missing at the three test subscribers | the node's log line at exit, `Subscriber::missingSequences()` in the tests; the fast play test: 99 made, 99 received, 0 lost at the subscriber, 0 dropped |
| input to output time | log line of the SDK callback to the send stamp of the frame, n = 40 of 40 matched: min 0.8, median 1.4, p90 2.0, **max 2.7 ms** (the earlier run: 0.7 / 1.4 / 2.8 / 17.7 ms) | the log (`raw frame:` line, 1 ms steps, floored) against column `%time` of `hypha topic echo -p /lidar_points --count 40`; both are UTC host time |
| conversion before the log line | `ToRosMsg` of 64000 points: median 0.10 ms, max 2.55 ms over 200 runs | a throwaway benchmark linked with `libhesai_driver_lib.a`, not part of the port |
| CPU | median 9 %, max 14 % of one core of the process, once a second for 31 s | `compare/sample_process.sh` (`/proc/<pid>/stat`) |
| memory | resident 123 MB at the first sample, 145 MB at the last (30 s); 5 threads (SDK parser and receive threads and the node's); busiest thread averages 4.5 % | same, `ps -L` |
| shared memory | the cloud topic's data segment is a 50,403,174 byte file, 28 slots of 1.8 MB; 3.3 MB of `/dev/shm` resident | `ls -l /dev/shm`, `du` |
| `~/state` | `callbacks_invoked: 36, callback_failures: 0, slow_callbacks: 0, log_lines_dropped: 0` | `hypha topic echo /hesai_ros_driver_node/state --count 1` |

What is not measured, and why. The time before the SDK's callback (UDP receive and parse, hundreds of microseconds a packet, the SDK's own
frame logic) is the SDK's and has no timestamp in the node. The input-to-output time starts at the log line, which is written after the conversion, so the 0.10 ms conversion is added by hand.
`hypha top` is a terminal view; it was not run, so its DROP column and `hypha node info` (which printed only the pid and the executable) are not evidence for the loss. There is
no tool for the time between two nodes' points of one node (finding "no tool for the input-to-output time").
The measurement is of a pcap source: a real lidar adds the network and the SDK's receive thread; the packet burst of a pcap frame (250 packets at once, because the SDK
sleeps once per frame) is not the 400 us spacing of a lidar.

**Frame size, rate and settings, summarised.** XT32: 64000 points, 1,664,156 bytes, 10 Hz. Cloud policy `hesai_cloud` (1 publisher, 2 subscribers, `maxDepth` 3) and
`cloud_max_bytes = 1_800_000` (8 % over a full frame; a larger cloud is refused with `TooLarge`, tested). What the docs said: `cpp-api.md` section 4 (growable unless `maxPayloadDynamic`; "sizing an
image or cloud pool is the developer's job"), section 7 (a policy; the example is an image of 8 MB), `engineering-traps.md` ("A growable publisher keeps bookkeeping..." and
"/dev/shm must hold the sum of the publishers' .data segments": slots = subscribers x (depth + 2) + history + loans, each `payload + 104`), guide section 4 "Queue sizing" and 10.5. They
give no number of bytes for a point cloud. With the default policy the same publisher would reserve 649 slots, 1.17 GB; with `hesai_cloud` 28 slots, 50.4 MB. The SDK allocates for up to
`maxPacketPerFrame x maxPointPerPacket` points (2000 x 256 for the XT32 `udp6_1_parser.h:82`, 4000 x 400 for the Pandar128 and OT128 `udp1_4_parser.h:116`, 5000 x 1024 where the model is not known `general_parser.h:765`) and, with `frame_frequency` below `default_frame_frequency`,
several frames in one cloud (`MultiSend`): `cloud_max_bytes` must be set for the model and the frequency.

## What a framework hand-over (Hypha issue #233) would have to offer to replace `Handover`

From what this node needed, in this order of necessity:

1. **A push from a thread the node does not run**, that never waits: the SDK's `Run` thread also parses the next packets; a wait there makes the SDK lose packets in its own buffers.
2. **Depth per kind of message.** One queue carries 7 message types (cloud, IMU, loss, PTP, correction, packets of a frame, every packet) in arrival order. The drop must be of the oldest of the *same* type: a burst of small messages
   must not push a 1.66 MB cloud out (`ABurstOfOneKindLeavesTheOtherKindQueued`). Upstream's ROS queues had a depth for each publisher (10, 20 or 200, 10).
3. **The overflow rule and its counter**: drop the oldest, count each drop, and make the count visible (here: a throttled warning when it happens and a line at exit; finding "no place for an application counter").
4. **A wake and a timed wait for the consumer.** The worker also has to notice the end of the pcap when nothing arrives (`popFor(timeout)`).
5. **Stop that drains**: the consumer publishes what is queued and then ends; `stop()` wakes a consumer that waits; the producers may still push afterwards (the SDK's threads end after the queue, so a stopped queue must stay safe to push into).
6. **Moves, not copies**, of a message of megabytes (`std::vector` moves in; the one copy is into the shared memory).

The best replacement would be a call that runs a function on the node's run thread (the thread that owns every endpoint): `node.post(f)` from any thread, with the depth, the overflow rule and the counter above.
The worker thread, the queue class, the stop sequence and the question of who owns the publishers would all go (`handover.h` is 111 lines, with 9 tests; the worker and the destructor about 40 lines of the node).

## Findings

```text
[hypha DOCS] Publishing from a thread the node does not own: the rule allows serialization but names no mechanism
Node:        inc/hesai_lidar/handover.h (the hand-over); src/hesai_ros_driver_node.cpp `handOver` (called on the SDK's Run thread) and `serve` (the worker that publishes); upstream SendPointCloud in src/manager/source_driver_ros1.hpp:232-234 published from the SDK thread
ROS 1 use:   ros::Publisher::publish from any thread; the driver publishes from the SDK's Run thread
hypha today: guide section 10.6 and cpp-api.md section 12.2: "One endpoint belongs to one thread at a time. A worker thread that publishes therefore owns its publisher, or every access to that publisher is serialized by the application." The hand-over example (examples/sensor_pipeline/src/cloud_processor.cpp:91) pushes from the run() thread only. cpp-api.md section 2.3: a latched topic's late subscriber "gets its sample from the publisher's housekeeping, so the publishing process must run its executor".
Impact:      Whether a thread Hypha did not create may push to an application queue is not stated (it works: 19 tests, and the push from a std::thread in MessagesPushedFromAnotherThreadArriveInOrder). Not stated either: whether the run thread's housekeeping of a latched publisher and the worker's publish() on that same Publisher are "serialized". The ptp and correction outputs are latched and published by the worker; they were not run on a bus (they need a lidar's PTC connection), so the case is unexercised.
Evidence:    ctest of the port, 19 of 19; `hesai_driver_EveryCloudOfTheCaptureArrivesWithItsSizeAndStamp` (publisher on the worker, 5 of 5 clouds, 0 missing). No latched output was published.
Proposal:    State in section 10.6 that a foreign thread may push to an application queue, and whether the housekeeping of a latched publisher may run while a worker publishes; or give a call that runs a function on the run thread (see the section on issue #233).

[hypha GAP] ugly: the port writes its own bounded hand-over class, and the node has a worker thread, a stop sequence and a polling timeout only because a foreign thread cannot hand a value to the run thread
Node:        ports/hesai_lidar/inc/hesai_lidar/handover.h (111 lines); src/hesai_ros_driver_node.cpp:~HesaiDriverNode and serve (about 40 lines)
ROS 1 use:   none; the driver pushes straight from the SDK thread to ros::Publisher, whose queue is the hand-over
hypha today: no hand-over header in the installed SDK (ls .sdk/include/hypha | grep -i handover prints nothing); only the example class CloudHandover (examples/sensor_pipeline/src/cloud_processor.cpp:91). cpp-api.md section 2.2: "hypha has no payload-free event channel"; "Only requestStop() and failRun() may be called from another thread" (guide 10.6).
Impact:      A class with depth per message kind (7 kinds), a drop counter, a timed pop, stop-and-drain, 9 tests; a worker that owns the publishers; a destructor that must stop the queue before joining and the SDK after. It is the only glue class of the port and untested by the framework. What a framework version would have to offer: the section "What a framework hand-over ... would have to offer".
Evidence:    ls .sdk/include/hypha | grep -i handover (empty); scripts/in-container.sh hesai_lidar: hesai_handover_test passes (9 cases).
Proposal:    A hypha::Handover (bounded, per message type, drop-oldest, counted, timed pop, stop-and-drain) in the SDK, or `Node::post(f)` that runs f on the run thread; document either beside section 10.6.

[hypha DOCS] Large messages: no sizing rule for a cloud, and the pool formula is only in engineering-traps.md
Node:        pub_ in src/manager/source_driver_ros1.hpp:129 (advertise<PointCloud2>, queue 10); src/hesai_ros_driver_node.cpp:setup, inc/hesai_lidar/qos.h
ROS 1 use:   a PointCloud2 with no declared size, from a sensor whose points per frame are device- and mode-dependent
hypha today: cpp-api.md section 4 ("a growable publisher reserves its pool at its first slot size, 4096 bytes per sample ... Sizing an image or cloud pool is the developer's job (examples/large_payload)"; examples/large_payload uses raw loans of an invented type, not a typed cloud) and section 7 (example policy for an 8 MB image). No bytes-per-point figure for PointCloud2. The formula for the memory (slots = subscribers x (depth + 2) + history + loans, each slot payload + 104 B; the default policy gives 649 slots) is in engineering-traps.md, not in the API page or the guide.
Impact:      The size was found by running: 64000 points x 26 B + 156 B = 1,664,156 B (hypha topic bw). The value of maxPayloadDynamic (1.8 MB) and a policy of 2 subscribers and depth 3 (28 slots, a 50.4 MB segment) had to be chosen by reading the trap page; the default policy would have been 649 x 1.8 MB = 1.17 GB of address space, with no warning at the advertise (only for a bounded publisher that exceeds the free /dev/shm). The point count of a model is not in the source (vet report row 5), and the SDK allocates up to 4000 x 400 points.
Evidence:    `hypha topic bw /lidar_points`: mean size 1664156 bytes; `ls -l /dev/shm`: 50403174 bytes for the cloud topic's .data; test ACloudAboveItsBoundIsRefusedAndTheNodeRunsOn: cloud_max_bytes 1_000_000 gives "/lidar_points not sent: TooLarge".
Proposal:    A worked sizing for a typed point cloud (points x point_step + header) in cpp-api.md section 4, and the pool formula next to it.

[hypha DOCS] The ROS-to-hypha map has no row for ros::Time().fromSec(double)
Node:        src/manager/source_driver_ros1.hpp:312, 325, 340, 385
ROS 1 use:   a stamp set from a double of seconds since the epoch, four times
hypha today: guide section 4 maps ros::Duration(s) to Duration::fromSeconds(s) and Time::now() to toRosTime(now()); no row for Time().fromSec. hypha::Time::fromSeconds(double) exists (hypha_base/time.h:202), and the guide does not name it.
Impact:      The port writes toRosTime(Time::fromSeconds(t)), found by reading the headers. toRosTime throws std::out_of_range outside 1970 to 2106 (message_stamp.h), which on the SDK's thread would end the process; the ROS 1 2038 guard of the driver keeps the call in range, so it was kept.
Evidence:    grep -n fromSec docs/ros1-migration-guide.md: no row; src/to_ros_msg.cpp.
Proposal:    Add the row, with the next finding's precision note.

[hypha DEFECT] Time::fromSeconds loses up to 256 ns on a time since the epoch, where ros::Time().fromSec keeps the nanoseconds the double holds
Node:        src/to_ros_msg.cpp (four stamps: cloud, UdpFrame, UdpPacket, Imu), via hypha_base/time.h:202
ROS 1 use:   ros::Time().fromSec(1700000001.25) is secs 1700000001, nsecs 250000000
hypha today: Time::fromSeconds computes `seconds * 1e9` in a double (time.h:209) and then converts to int64: at 1.7e9 s the product is 1.7e18, where a double has steps of 256 ns. The doc comment says only "the fractional part is truncated toward zero".
Impact:      Every stamp the driver sets is up to 256 ns off the stamp the ROS node wrote, and values that a double holds exactly (x.25 s) change: 250000000 became 249999872. The point times in the cloud (floats of seconds, a different field) are unaffected. The conversion test accepts 256 ns; a stamp-by-stamp comparison with the ROS 1 node would show the difference.
Evidence:    test ToRosMsg.ImuCarriesAccelerationAndAngularVelocityAsTheSdkGaveThem before its tolerance: `message.header.stamp.nsecs Which is: 249999872; 250'000'000U Which is: 250000000` (build log of the first run). Pure arithmetic: no shared memory, so `hypha clean` changes nothing.
Proposal:    Split the seconds into whole and fraction before scaling, or document the loss and offer Time::fromSeconds(long double) or a (secs, nsecs) constructor.

[hypha DOCS] Unselected config branches: the guide does not point to config().ignore()
Node:        config/config.yaml (lidar_udp_type, pcap_type, serial_type); the branch is chosen by source_type in src/manager/source_drive_common.hpp:19,41; src/read_driver_param.cpp
ROS 1 use:   a YAML file with several source blocks of which the code reads one
hypha today: guide section 2.3 and section 9: "A parameter key that nothing read stops the node at start." cpp-api.md section 9 documents cfg.ignore(keyOrPrefix, reason) for a branch the code does not take. The guide does not name ignore(), and a reader of the guide alone would remove the unselected blocks, or have the node refuse its own sample file.
Impact:      None once found: the port keeps the blocks of the sample TOML and ignores the unselected ones. It works: the manifest rows are `SOURCE_IGNORED` with the reason, and an info line "not read on purpose" is logged.
Evidence:    `hypha topic echo /hesai_ros_driver_node/introspection`: key "lidar_udp_type" value "source_type does not select the lidar connection" source 4; startup_unread (a key nothing reads) exits 78.
Proposal:    One sentence in guide section 2.3 pointing to ignore().

[hypha GAP] ugly: sensor_msgs has no point_cloud2_iterator.h or addPointField, so the cloud's field table and point layout are written by hand
Node:        src/to_ros_msg.cpp ToRosMsg(const LidarDecodedFrame&, ...), upstream source_driver_ros1.hpp:274-291 and 316-331
ROS 1 use:   sensor_msgs::addPointField and sensor_msgs::PointCloud2Iterator<T> (point_cloud2_iterator.h) to lay out and fill a cloud
hypha today: .sdk/include/sensor_msgs has PointCloud2.h and PointField.h only (generated message types); no helper header (ls .sdk/include/sensor_msgs). Guide section 5 lists no iterator row (its tf2/LinearMath row says "The SDK ships no math types" and names no point cloud helper).
Impact:      A CloudPoint struct (#pragma pack, static_assert 26 bytes), a six-entry field table with offsetof, and a memcpy per point replace six iterators: about 30 changed lines in a logic function, beyond the edits section 5 allows. Not a workaround of a missing Hypha feature in the brief's sense (the helpers are ROS library code), but every ported driver that fills a PointCloud2 will write the same thing.
Evidence:    ls /Users/vitpe/git/Hypha-playground/.sdk/include/sensor_msgs (no point_cloud2_iterator.h); hesai_conversion_test PointCloudHasTheFieldsOfThePointsInOrder and the 5 node tests on the cloud's bytes pass.
Proposal:    Ship a header-only PointCloud2 modifier and iterator (their ROS API names), or a guide row that says to write the layout.

[hypha DOCS] Section 10.6 does not say that started() must not block, and gives no pattern for a driver whose start waits for a device
Node:        src/hesai_ros_driver_node.cpp:serve (sdk_.Start()); upstream hesai_ros_driver_node.cc:106 (demo_ptr->Start())
ROS 1 use:   HesaiLidarSdk::Start() blocks until the first packet of the lidar has arrived (hesai_lidar_sdk.hpp:203-214), with no timeout unless recv_point_cloud_timeout is set; upstream's main blocks in it, with ros::init done and the SIGINT handler a flag
hypha today: section 10.2: "started(hypha::Node&) runs after every check, just before the run. Start worker threads and send latched messages there." Section 10.6 shows a worker started there. Nothing says that the run (state, stop) begins only when started() returns.
Impact:      First attempt (wrong): sdk_.Start() in started(), since the call is "start". With no lidar the node printed its banner and then nothing: no `~/state`, `hypha topic list` showed no traffic, and SIGTERM had no effect (it is kept for the run, which had not begun); SIGKILL was needed. Fix: Start() runs on the worker, the destructor stops the SDK's init (which needed a repeat, see UPSTREAM.md), and a test (ALiveSource...) keeps the behaviour. By reading, the upstream node has the same wait, and its flag-only SIGINT handler (`sig_recv`, checked after `Start()` returns) cannot end it either.
Evidence:    `hesai_ros_driver_node config/hesai_lidar.toml` (source_type 1, no lidar) in the container: "still running after SIGTERM, 5 s", `hypha topic list`: "(no traffic seen in 1s)". After the change the test passes 15 of 15 under 24 busy loops.
Proposal:    One sentence in section 10.2 or 10.6: started() must return; anything that waits for a device runs on the worker.

[hypha DOCS] Section 10.10's start-up test "a file without its [ports.*] tables exits 78" fails for a node whose outputs are all optionalTopic
Node:        test/startup_exit_code.cmake (the `noports` case of examples/sensor_pipeline), src/hesai_ros_driver_node.cpp:setup
ROS 1 use:   every output of the driver is off unless its flag or topic is set (send_point_cloud_ros default false, ros_send_*_topic NULL_TOPIC)
hypha today: guide section 10.10 item 2: "one without its [ports.*] tables, and expect exit 78". cpp-api.md section 5.3: with optionalTopic, a missing table disables the port. The seven outputs are optionalTopic, so the table is not required.
Impact:      The copied case did not apply: the node ran with every output off and exited 0 at the end of the pcap. The case was removed and the missing-table refusal is not tested; a node with every output off is valid, and useless (nothing says so).
Evidence:    first run of the copied script: `hesai_ros_driver_node noports: exit code '0', expected 78` (3 of 18 failed on that run).
Proposal:    Say in 10.10 that the case applies only when a port is required.

[hypha GAP] An application counter, here the hand-over's drops, has nowhere to go: not in ~/state, not in hypha::metrics(), not in hypha top
Node:        src/hesai_ros_driver_node.cpp:handOver, ~HesaiDriverNode
ROS 1 use:   none (the ROS publisher queue drops silently); PORTING.md asks for "samples lost or refused (the node's ~/state and hypha top)" and for the hand-over's own counter
hypha today: `~/state` (hypha_msgs/NodeState) holds callbacks_invoked, callback_failures, slow_callbacks, log counters and the cycle rows; hypha::metrics() reads the node.*, schema.*, log.*, integrity.*, loan.* counters (metrics.h); recordConfig puts a value in the manifest at start, not a running count.
Impact:      The drop count is a throttled warning when it happens and a line when the node exits (`hand-over: N messages dropped`); the tests read the line. A supervisor or hypha top cannot see it.
Evidence:    `hypha topic echo /hesai_ros_driver_node/state --count 1`: no field for it (output in Performance).
Proposal:    `hypha::recordMetric(name, value)` or an application counter row in NodeState.

[hypha GAP] hypha topic echo -p cannot print the send stamp alone, and no tool gives the input-to-output time of a node
Node:        the measurement in test/performance.sh
ROS 1 use:   rostopic delay or a header stamp compared with now (ROS 1 has `rostopic delay` for header stamps)
hypha today: `hypha topic echo -p` prints every column of a message; `%time` is the frame's send stamp (tools.md); `hz` and `bw` give rate and size.
Impact:      The input-to-output time of the node, from the SDK callback to the send stamp, was measured from two sources: the log line the callback writes (1 ms steps) and the `%time` column of `echo -p`. For a cloud each CSV row is 64000 x 6 values plus the array: 1.7 million columns (12 messages took 3.4 s to print), cut to its first field by `cut -d, -f1`. Not instrumentation in the node, but the log line is part of the node's output and the match is by nearest preceding line.
Evidence:    `hypha topic echo -p /lidar_points --count 12 | cut -d, -f1` in the container: 12 stamps after 3.4 s.
Proposal:    `echo -p --fields %time` or `hypha topic delay`.
```

## Not finished

- **Source type 3** (the packets of a recorded `UdpFrame` topic, upstream `pkt_sub_`, `crt_sub_`, `ReceivePacket`, `ReceiveCorrection`, `SpinRos1`): refused at start with exit 78. It feeds the SDK's `origin_packets_buffer_` from a callback and sleeps 10 ms
  while it is full, which a Hypha callback must not do (guide section 6); a port would put the packets through a hand-over into a worker that waits. Not decided, not written.
- **Several lidars in one process** (`NodeManager` over `lidar:`): one process per lidar, each with its TOML and `[node].name`.
- **A real lidar, the PTC connection, the IMU, PTP and correction topics, `use_gpu`, serial source**: no hardware and no capture of a model with an IMU; the SDK's PTC client and serial source are built (OpenSSL on) and never run. The conversions of IMU, PTP and correction are unit-tested; their publishing on the bus is not.
- **A comparison with the ROS 1 node**: not done (no ROS in the container for this port; no compare/hesai_lidar). The stamps differ from ROS's by up to 256 ns (finding).
- **`hypha launch`** with the unit file was not started; **`hypha top`** was not run (interactive).
- The first cloud of a pcap has one packet less than the others (the SDK keeps the first packet to find the model); that is the SDK's behaviour, kept.
