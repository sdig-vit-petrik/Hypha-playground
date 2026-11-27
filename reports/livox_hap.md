# livox_hap: port report

Never run against a real HAP; tested against a simulated source that implements the HAP's UDP protocol as the SDK's own
wiki describes it (the discovery broadcast and its answer, the 0x0100 and 0x0101 commands with their acknowledgements, the
work mode, point packets of 96 points and IMU packets, with the CRCs of the command frames), bringing the lidar to streaming
through the unchanged Livox-SDK2; not covered: a real lidar's timing, its motor start-up, its push messages and fault
codes, a lidar that refuses a setting or sends a bad packet, gPTP, multicast, more than one lidar, the SDK's log and
upgrade paths, and a comparison with the ROS 1 node's output (no ROS here).

Upstream: livox_ros_driver2 master `2144554`, ROS 1 side only, on Livox-SDK2 `c0796f0` (`ports/livox_hap/UPSTREAM.md`).
Hypha: `e92bcf76a345` (`HYPHA_COMMIT`). Built and run in the builder container
`ghcr.io/sdig-vit-petrik/hypha-builder:7e0b6c31bec7-arm64` (GCC 15.2, CMake 4.2.3) by `scripts/in-container.sh livox_hap`.

Status: the node is ported and runs on the bus. `scripts/in-container.sh livox_hap` from an empty build directory ends with
`100% tests passed, 0 tests failed out of 23` and `Total Test time (real) = 97.04 sec` (the host's load average was 3.95 5.82 7.44 at its start and 6.10 8.66 8.58 at its end). What works, in the simulated source's terms: discovery, the configuration of the lidar, the work mode, the stream of frames at the rate of a HAP (452,000 points a second) with the stamps, point counts and values the
simulator sent, the custom message, the low data type, the 200 Hz IMU, a stop on SIGTERM while streaming and while no lidar is there, and exit 78 for seven refused start-ups. Not finished: see "Not finished" at the end.


## What was run, and what was not (the simulated source)

**The simulator is `test/lidar_simulator.cpp`** (one file, plain sockets, no Hypha, no SDK code), written from the HAP protocol
document of the SDK2's wiki (`Livox-SDK-Communication-Protocol-HAP(English).md`, commit `691252d`, "wiki" below; the SDK2 README links
to it and it is not in the SDK2 tree) and from the SDK's sources where the wiki is silent, each cited in the simulator's comments:

| Layer | What the simulator does | Taken from |
|---|---|---|
| addresses | the lidar is `127.0.0.2`, the host the address of the container's first interface (`hostname -i`, 172.17.0.2): two addresses of one machine, so that a broadcast and a unicast take the route a real lidar's would | `sdk_core/device_manager.cpp:CreateDetectionChannel`, `OnData` (a packet from the host's own address is ignored) |
| discovery | answers the `255.255.255.255:56000` request (`cmd 0x0000`) with ret_code, device type 10, serial number, address, command port 56000, from its own port 56000 | wiki 4.1; `DetectionData` in `sdk_core/comm/define.h`; `OnData` (the answer must come from port 56000) |
| frames | `0xAA`, version, length, sequence, command, type, sender, CRC-16/CCITT-FALSE of the first 18 bytes, CRC-32 of the data; a request with a wrong CRC is not answered and is counted (`bad_frames=0` in the summaries of the performance runs) | wiki 3.1 and the CRC table (6); `sdk_core/comm/sdk_protocol.cpp:CheckPreamble` |
| commands | `0x0101` get: the firmware type (1: the application, not the loader); `0x0100` set: acknowledged (`ret_code 0, error_key 0`) and applied: data type (key 0x0000), pattern (0x0001), blind spot (0x0013), attitude (0x0012), the destinations of points and IMU (0x0006, 0x0007), work mode (0x001A), IMU switch (0x001C); every set command is logged in its summary | wiki 4.2 (key table); `build_request.cpp`, `command_impl.cpp` |
| work state | streams only when the work mode SAMPLING (1) was set and `--start-delay-ms` has passed (the motor's start-up, wiki 1.2: up to 10 s on a real HAP; 300 ms in the tests) | wiki 1.2, 4.2 key 0x001A |
| points | UDP packets of 96 points from port 57000 to the destination it was given (else the sender of the commands), data type 1 (14 bytes a point, mm) or 2 (8 bytes, cm), the 36 byte header with `time_interval` 2124 (212.4 us), `dot_num` 96, the type of time (0 or 1), a timestamp in ns, CRC-32 | wiki 2.1, 2.2, 2.3; `LivoxLidarEthernetPacket` in `include/livox_lidar_def.h` |
| IMU | one sample a packet from port 58000, 200 per second, 24 bytes (gyro in rad/s, acc in g), `data_type 0` | wiki 2.3 (the table says "200kHz": a typo, the sample is 200 Hz) |
| values | the point `g` of the stream has `x = 1000 + 37 g mod 20000` mm, `y = -5000 + 53 g mod 10000`, `z = -1000 + 29 g mod 2000`, reflectivity `g mod 251`, tag `g mod 7`; the stamp of packet `n` is `1.7e18 + n x 212,400` ns (a multiple of 100 ms) | `test/stream_formulas.h`, which the simulator and the tests include |
| faults | `--drop-acks=N` leaves the first N acknowledgements of the driver's settings unsent; `--time-type=0` stamps with no synchronisation | |

**What the tests exercise:** the whole path from the UDP socket to the bus, through the unchanged Livox-SDK2: discovery, the firmware query, the host
configuration, the driver's settings and their acknowledgements and repeats, the work mode, the IMU switch, the data and IMU callbacks on the SDK's
threads, the hand-over, the frames, the messages. **What is below the SDK and tested without it** (`livox_hap_conversion_test`, 12 cases): the packet
bytes as the SDK's callback hands them over (`LivoxLidarEthernetPacket`), into points, frames and messages, with no socket and no thread.
**What is not exercised:** a real lidar and its clock, its push messages (`0x0102`), its status and fault codes, its refusal of a command
(the simulator always answers `ret_code 0`; upstream treats a refusal as an acknowledgement and that was not run), a log or an upgrade, multicast,
and a second lidar. The simulator answers the discovery by unicast to the sender; the wiki says a real lidar answers by broadcast
(1.3, note 1). The SDK has a socket bound to the broadcast address for that (`detection_broadcast_socket_`); the broadcast answer was not tried.

## Decisions

**Target: `hypha::ApplicationNode`, started by `hypha::runNode`.** Rule: guide section 10.1, "It owns worker threads". The vendor SDK owns the
threads that talk to the lidar and calls the driver back from them (`DataHandler::Handle`, `GeneralCommandHandler`, on the SDK's IO threads); upstream
added three of its own: `PubHandler::RawDataProcess` and the two poll threads of `driver_node.cpp`. There is no timer and no input topic, so there is
no cycle (guide 10.1, rows 1 and 2, do not apply). `main` is one statement.

**The class** (`src/livox_hap_node.cpp`, one `LivoxLidarPublisher`, 222 lines with its comments) holds four things, each in one place:

| Where | What |
|---|---|
| constructor | the parameters (bus not joined): `readDriverConfig()` and two keys of the node; the frame builder and the bring-up of the lidar |
| `setup()` | the three publishers, one `advertise` each |
| `started()` and `onLidarPacket` | the SDK started (`initSdk`), its callbacks registered; the data callback converts nothing, it copies the packet and `handOver`s it |
| `serve()` | the worker: the only user of the publishers and of the frame builder once it runs |

The rest is in four files: the ported logic of `pub_handler.cpp` (`src/lidar_pub_handler.cpp`: packets to points, the extrinsic, the frame cut), the
commands that bring a lidar up (`src/lidar_bring_up.cpp`: the callbacks of `livox_lidar_callback.cpp` for one lidar), the messages
(`src/to_ros_msg.cpp`: `Lddc::InitPointcloud2Msg`, `InitCustomMsg`, `InitImuMsg`) and the parameter reader (`src/driver_config.cpp`); the hand-over
(`inc/livox_hap/handover.h`) and the service policies (`inc/livox_hap/qos.h`) are new.

**Threads.** The SDK calls back on its data thread (packets) and its command thread (acknowledgements and their timeouts: `LidarBringUp`). The one worker
does what `RawDataProcess` (packets to points and frames), the cloud poll thread and the IMU poll thread did, behind one `Handover<RawPacket, ImuData>`
(section 10.6, "a bounded hand-over from a callback to a worker"): a depth for each kind, so a burst of packets cannot push the IMU out. The destructor
removes the observer and uninitialises the SDK first (nothing is handed over after), then stops the hand-over, joins the worker and logs the drop count.
`started()` returns at once: `LivoxLidarSdkInit` binds its sockets and starts its threads, and the lidar is found asynchronously, one search a second.

**Upstream items, one line each** (ROS 1 side; `lddc.cpp` unless said):

| ROS 1 item | Became |
|---|---|
| `ros::init(..., "livox_lidar_publisher")`, `DriverNode : ros::NodeHandle` (`livox_ros_driver2.cpp:36-46`) | `runNode<LivoxLidarPublisher>(argc, argv, "livox_lidar_publisher")`; `[node].name`; `argv[1]` is the parameter file |
| `getParam` `xfer_format` (0 PointCloud2, 1 CustomMsg, 2 PCL) | which of `[ports.outputs.points]` and `[ports.outputs.custom_points]` has a topic; an empty topic is off, both off is refused (exit 78); 2 (`pcl::PointCloud`, needs PCL) is not ported |
| `getParam` `multi_topic` (and `kMaxSourceLidar`, `CacheIndex`) | none: one node is one lidar; a second lidar is a second process with its own TOML and `[node].name` (guide Step 8). The topics are not named by the lidar's address |
| `getParam` `data_src` (0 raw lidar; 1, 2 refused upstream) | none: the node is the raw lidar |
| `getParam` `publish_freq` (clamped to 0.5..100) | `publish_freq`, optional 10.0, `range(0.5, 100.0)`: a value outside it refuses the node (guide 2.3), where upstream clamped |
| `getParam` `frame_id` | `frame_id`, optional `"livox_frame"` (upstream's default); the IMU message takes it too, where upstream wrote the literal `"livox_frame"` (`lddc.cpp:InitImuMsg`) |
| `getParam` `output_data_type`, `enable_lidar_bag`, `enable_imu_bag`; `Lddc::CreateBagFile`, `rosbag::Bag` | none: `hypha record` replaces the bag |
| `getParam` `user_config_path`; the JSON file `config/HAP_config.json`; `ParseCfgFile`, `LivoxLidarConfigParser` (rapidjson) | the one TOML file (table below); the JSON text that the SDK insists on is written from it (`toSdkConfig`) to a temporary file the SDK reads in `LivoxLidarSdkInit` |
| publisher `livox/lidar`, `PointCloud2`, queue 256 (`GetCurrentPublisher`, `multi_topic` 0) | `Publisher<PointCloud2>`, `[ports.outputs.points]` = `/livox/lidar`; bound `maxPayloadDynamic(1024 + max_points_per_frame x 26)`; policy `livox_cloud` (depth 3) |
| the same, `livox_ros_driver2::CustomMsg` | `Publisher<CustomMsg>`, `[ports.outputs.custom_points]`; bound `1024 + max_points_per_frame x 19`; policy `livox_cloud` |
| publisher `livox/imu`, `sensor_msgs/Imu`, queue 256 (`GetCurrentImuPublisher`) | `Publisher<Imu>`, `[ports.outputs.imu]` = `/livox/imu`; policy `livox_imu`, `maxDepth = 256`; off when the topic is empty (the IMU packets are then not even copied) |
| `LdsLidar::InitLdsLidar`, `LivoxLidarSdkInit`, `SetLivoxLidarInfoChangeCallback`, `SetPointCloudsCallback` (`LivoxLidarAddPointCloudObserver`) | `initSdk()`, then the two registrations in `started()`; a failed init was logged and the node ran on without a lidar (`livox_ros_driver2.cpp:99-103`): it is a `ConfigError`, exit 78 |
| `LivoxLidarCallback::*` (data type, pattern, blind spot, attitude, work mode, IMU enable, with their repeats) | `LidarBringUp`; one acknowledgement callback for the four commands that were four near copies, the work-mode and IMU callbacks as upstream |
| `PubHandler::OnLivoxLidarPointCloudCallback` | `onLidarPacket`: a packet of another address is dropped; the IMU packet and the point packet are copied and handed over |
| `PubHandler::RawDataProcess`, `LidarPubHandler`, `CheckTimer` | the worker, `LidarPubHandler::PointCloudProcess` and `CheckTimer` |
| `Lds::StoragePointData`, `QueuePushAny`, `Semaphore`, `PointCloudDataPollThread`, `Lddc::PublishPointcloud2` | the worker publishes the frame it just cut |
| `Lds::StorageImuData`, `LidarImuDataQueue`, `ImuDataPollThread`, `PublishImuData` | `Handover` kind `ImuData`; the worker publishes it |
| `LidarCommonCallback::OnLidarPointClounCb`, `LidarImuDataCallback` | none: they only forwarded to `Lds` |
| main thread `while (ros::ok()) usleep(10000)`; `DriverNode::~DriverNode` (`RequestExit`, `exit_signal_`, joins) | `runNode`; the destructor above |
| timers, services, subscribers, TF, `dynamic_reconfigure`, diagnostics | none upstream (`grep` of `src/`); none |
| `DRIVER_INFO`, `DRIVER_ERROR`, `printf`, `std::cout` | `HYPHA_LOG_INFO/WARN/ERROR`; the SDK's own console log (spdlog) is unchanged |
| `ros::Time(timestamp / 1e9)` (3 places) | `hypha::toRosTime(hypha::Time::fromNanos(...))`: exact nanoseconds |
| `header.seq` of the custom message (`msg_seq`) | the publisher writes it |

**Parameters** (`config/livox_hap.toml`; every field of `config/HAP_config.json` and of `launch_ROS1/msg_HAP.launch`):

| ROS 1 | TOML |
|---|---|
| launch `publish_freq`, `msg_frame_id` | `publish_freq`, `frame_id` |
| launch `xfer_format`, `multi_topic`, `data_src`, `output_type`, `lidar_bag`, `imu_bag`, `bd_list`, `lvx_file_path`, `rviz_enable`, `rosbag_enable` | see the items above; the last four are unused or rviz and rosbag, out of scope |
| JSON `lidar_summary_info.lidar_type` (8) | none: the one value of the SDK2 path |
| JSON `HAP.lidar_net_info.{cmd,push_msg,point_data,imu_data,log_data}_port` | `[lidar_net_info]`, the same five keys, required (56000, 0, 57000, 58000, 59000) |
| JSON `HAP.host_net_info.cmd_data_ip` | `[host_net_info] cmd_data_ip`, required, an IPv4 address |
| JSON `HAP.host_net_info.{cmd,push_msg,point_data,imu_data,log_data}_port` | `[host_net_info]`, the same five keys, required |
| JSON `HAP.host_net_info.{push_msg,point_data,imu_data,log_data}_ip` | none: the SDK reads no such key (`ParseHostNetInfo`); the sample file sets them and nothing uses them |
| JSON `lidar_configs[0].ip` | `[lidar_config] ip`, required |
| JSON `lidar_configs[0].{pcl_data_type, pattern_mode, blind_spot_set}` | `[lidar_config]`, the same keys, optional (left out: not sent to the lidar), `range(1, 2)`, `range(0, 1)`, `range(50, 200)` (wiki 4.2) |
| JSON `lidar_configs[0].dual_emit_en` | none: the HAP has no such key |
| JSON `lidar_configs[0].extrinsic_parameter.{roll, pitch, yaw, x, y, z}` | `[lidar_config.extrinsic_parameter]`, the same keys, optional, 0 as upstream |
| (new) | `handover_depth`, required, 1 to 2^20: packets of each kind the hand-over holds (upstream's queue grew without bound) |
| (new) | `max_points_per_frame`, required: the largest frame, for the publishers' bound |

A key left out has the value it had upstream. Values are checked for range where upstream or the protocol gives one; the ports are not (the SDK refuses a
port it cannot bind, and the node then exits 78).

**Time.** The stamp of a message is the time of its first point or sample: `toRosTime(Time::fromNanos(ns))`. Upstream divided the nanoseconds by 1e9 into a
double, which holds 1.7e9 s to 238 ns; the port's stamp is the nanosecond the lidar sent (the tests compare it exactly), and the field `timestamp` of each point stays a
double of nanoseconds as upstream wrote it (256 ns resolution at this date). A lidar that is not synchronised (type of time 0) is stamped with `hypha::now()`
where upstream read `std::chrono::high_resolution_clock`, and the frame period of that mode is timed with `hypha::steadyNow()` (upstream: the system clock again). A stamp that does not fit
a ROS time (after 2106) throws `std::out_of_range` in the worker, which ends the run with `failRun` (exit 70).

**Point cloud.** 26 bytes a point (x, y, z, intensity as float32, tag and line as uint8, timestamp as float64 at offsets 0, 4, 8, 12, 16, 17, 18),
as `InitPointcloud2MsgHeader` laid them out. The cloud is built by one `memcpy` of a packed struct for each point, as the hesai port did (no iterator in `sensor_msgs`:
also seen in hesai_lidar).

**Policies** (`inc/livox_hap/qos.h`): `livox_cloud` (1 publisher, 2 subscribers, `maxDepth` 3) for `PointCloud2` and `CustomMsg`; `livox_imu` (4 subscribers, depth 256, first slot 512 bytes). Sizing is under Performance.

**Behaviour kept from upstream, said once** (each with its evidence in `ports/livox_hap/UPSTREAM.md`, "What the SDK does"): a lidar that refuses a setting is treated as
having accepted it; the IMU switch is not repeated after a timeout; the work-mode callback sleeps a second on the SDK's command thread before it repeats; the IMU's `linear_acceleration`
is in g, as the lidar sends it, not in m/s^2; `lidar_id` of the custom message is the low byte of the lidar's address; a lidar that goes silent is not noticed (no frame is published, nothing is reported, the SDK
keeps searching): the response to a stale or missing lidar is "no output", as upstream.

**Behaviour changed from upstream, said once** (`logic_changed` in `METRICS`): the publish frequency outside 0.5 to 100 Hz is refused, not clamped; the IMU message takes the `frame_id` parameter;
frames made before the lidar is sampling are dropped, not queued (up to 16, behind a 3 s sleep, to be published late); the queue between the SDK's thread and the worker is bounded and counted; a packet with no point, one shorter
than its header and one with fewer bytes than its points are dropped, where upstream divided by zero or read past the packet; the blind spot is read as the integer it is (upstream cast it to `int8_t`, which turns the
documented 200 cm into -56); `dual_emit_en` is not sent.

**Not ported, said once.** `xfer_format` 2 (PCL); `multi_topic` and several lidars in one process; the other lidar models (Mid-360 and the rest: their data types, line numbers and ports); the ROS 2 side; the rosbag output; the spherical and double-echo data types;
the rviz and launch files (`launch/livox_hap_units.toml` replaces the launch file); multicast (`multicast_ip`, which the HAP's JSON sample does not set).


## Checklist (guide section 9; for an `ApplicationNode` the step, `silence_ms` and verdict items do not apply, section 10)

- [ ] Logic files have no diff except the edits of section 5. Open: the ported files keep the upstream expressions, order and comments
  of the point conversion, the extrinsic matrix, `CheckTimer` and the message fields, but they differ beyond section 5 by `logic_changed=18` lines
  (`METRICS`; "Behaviour changed from upstream" above), and the C++ is arranged for one lidar and the HAP's two data types: the types of
  `comm.h`, `PubHandler`'s second thread and the `Lds` queues are gone.
- [x] No file reformatted, no comment removed that stays valid. The ported files are new files made from the upstream ones; they keep two-space
  indentation and the upstream comments of the logic (`//convert to standard format and extrinsic compensate`, `//pub config`, `//First Set`,
  `// Enable time synchronization`, `// temporary resolution`, ...). The comments left out belong to glue that is gone
  (`// ros::Publisher`, `// NOT USED`, the `#if 0` blocks of ROS 2).
- [x] Every test that existed before exists and passes. Upstream has none (`UPSTREAM.md`). The 23 tests below are new.
- [ ] The step has tests for usable, stale and never-arrived inputs. Not applicable: no step and no input topic (section 10). In their place: the 13 node tests
  against the simulated lidar (a lidar that streams, one that is not there, one at another address, one that does not answer a command), the 12 conversion cases, the 8 hand-over cases, the 2 configuration cases, the 7 start-up cases.
- [x] No ROS header, `ros::` name or catkin call remains. Evidence: `grep -rnE '#include <ros/|ros::|catkin' ports/livox_hap --include='*.h' --include='*.cpp' --include='*.hpp' --include='CMakeLists.txt'` printed nothing (exit 1).
- [x] Every topic comes from `[ports.outputs.<name>]`; no code fallback. Evidence: three `advertise("<port>", optionalTopic, ...)`; `test/node.toml` and `config/livox_hap.toml` set each table.
- [ ] Every tuning value comes from the TOML; each is range checked. Open on both halves: the node's own two keys, the frequency, the three settings of the lidar and its addresses are
  checked (`startup_badvalue`, `startup_noip`: exit 78); the ports are not, as upstream (the SDK refuses a port it cannot bind: `startup_nohost`). Left in the code, as upstream has them:
  the 6 lines of the HAP (`kLineNumberHAP`), the 99 ms a synchronised frame must last, the 1 s of the work-mode retry and of the throttled warnings.
- [x] Every input port has `silence_ms`: not applicable, no input port.
- [x] No input has an age limit besides `silence_ms`: not applicable.
- [x] The response to a missing or stale input is explicit. The one input is the lidar: not there, the node reports `~/state`, publishes nothing and ends on SIGTERM
  (`ANodeWaitingForItsLidarReportsItsStateAndEndsOnTerminate`); gone after it streamed, upstream has no rule and the port publishes nothing either (it does not notice).
- [x] `main` only calls `hypha::runNode`; a second argument stops the node with status 2. Evidence: `livox_ros_driver2_node a.toml b.toml` printed `usage: livox_lidar_publisher [parameter_file]` and exited 2 (run once by hand in the container).
- [x] The logged snapshot shows the expected topics and period. Evidence: `hypha topic echo /livox_lidar_publisher/introspection --count 1` lists the configuration rows (echo prints 16 of "29 total": `parameter_file`, `publish_freq` 10, `frame_id`, the five `lidar_net_info.*` and the host's `host_net_info.cmd_data_ip` 172.17.0.2 and its ports, `lidar_config.ip` 127.0.0.2, `lidar_config.pcl_data_type` 1) and the publishers `/livox/lidar` (`sensor_msgs/PointCloud2`) and `/livox/imu` (`sensor_msgs/Imu`), with no `custom_points` (off); `hypha topic list` while the lidar streams shows `/livox/imu`, `/livox/lidar` and the node's `state` and `introspection`, and with no lidar only the last two. There is no period: no timer.
- [ ] Step 7 was done on the bus, and its results are recorded. Partly. 1 start with the TOML, 2 manifest (above), 3 `topic list` (above), 5 `hypha topic hz /livox/lidar`
  and `/livox/imu` (Performance), 8 negative start checks (exit 78 for a missing, a malformed, an unread-key, an out-of-range, a bad-address, an
  all-outputs-off and a host-address-that-is-not-ours file; exit 2 for two arguments), 9 SIGTERM ends the run with status 0, waiting and streaming.
  Not done: 4 and 6 (no input publisher to start or stop: the input is the SDK's socket), 7 the comparison with the ROS 1 node's output (no ROS 1 here, so no golden output).
- [x] A `hypha launch` unit and an installed TOML file exist. Evidence: `launch/livox_hap_units.toml`; `cmake --install` of the build put `bin/livox_ros_driver2_node`, `share/hypha-ports/livox_hap/livox_hap.toml` and `.../livox_hap_units.toml` under the prefix (the SDK's libraries are not installed: its directory is `EXCLUDE_FROM_ALL`). `hypha launch` itself was not started.
- [x] Every blocker, gap, defect and documentation fault found is reported below; no blocker is open.

## Also seen in hesai_lidar

One line each; the evidence this port adds is after the dash.

- **A hand-over class of its own (#233)** and **publishing from a thread the node does not own**: `inc/livox_hap/handover.h` is `hesai_lidar`'s class again (a depth for each kind, drop the oldest of the kind, a count, stop and drain), 107 lines, 8 tests, `pop()` without the timeout
  (nothing here waits for a pcap to end), and the same destructor order: the SDK first, then the queue, then the join. Both ports needed the same six things, in the same order (hesai_lidar, "What a framework hand-over ... would have to offer"); what this port adds
  is that the worker also does the work of the frames (4,708 packets a second converted and framed on it), so the proposal there, `Node::post(f)` running `f` on the run thread, would put that on the run thread too; and the SDK's thread pushes a packet of 1.4 kB, a `std::vector` allocation each, 4,708 times a second.
- **Large messages: no sizing rule for a cloud (#241)**: this port sized the topic from the docs and a measurement (Performance, "Sizing"); the pool formula of `engineering-traps.md` held to the byte (28 slots, 72,831,846 bytes).
- **No `PointCloud2` iterator (#242)**: the cloud is one `memcpy` of a packed 26-byte struct for each point; nothing more to add.
- **`Time::fromSeconds` loses up to 256 ns (#243)**, and the map has no row for `ros::Time(double)` or `ros::Time(sec, nsec)`: this port never calls `fromSeconds`; the lidar's stamp is nanoseconds, so it is `toRosTime(Time::fromNanos(ns))`, and the test `EveryFrameOfTheStreamArrivesWithItsPointsAndStamp` compares the stamp of every frame to the nanosecond.
  The guide's table has no row for building a stamp from integer nanoseconds either.
- **No tool gives the input-to-output time (#232)**, and `echo -p` prints every point as columns: here the reference was the simulator's own send times, and the frame's `%time`; `echo -p` of one frame is 1.2 million columns and `cut -f1-60` keeps what is needed (`test/frames_report.py`).
- **An application counter has nowhere to go (#121)**, and **an ApplicationNode's state cannot say that its device is absent**: the hand-over's drop count is a log line at exit; and the lidar's state (not found, found, configured, sampling: `LidarBringUp::IsSampling()`) is in no field of `~/state` (`hypha topic echo /livox_lidar_publisher/state` shows `callbacks_invoked`, nothing of the lidar).

## Findings

```text
[hypha GAP] One policy per message type: the policy headers of two lidar ports cannot be included in one translation unit
Node:        inc/livox_hap/qos.h:28-43 (and ports/hesai_lidar/inc/hesai_lidar/qos.h:35-49); src/livox_hap_node.cpp
ROS 1 use:   a robot with two lidars of two vendors: one node subscribes both clouds, each a sensor_msgs/PointCloud2 on a topic of its own
hypha today: cpp-api.md section 7 and guide 10.5: "map the message type to it with hypha::QosOf<M> in a header that both ends of the topic include"; QosOf<M> is a class template specialised once per C++ type, though the same section says a
             policy belongs to a topic ("A topic's service limits ... belong to the topic"). The Qos option of one port overrides the map.
Impact:      A port that publishes a type that other ports publish also (PointCloud2, Imu: every lidar driver) specialises QosOf for it with its own limits. The two headers of two ports then name the same specialisation, and one translation unit
             that includes both does not compile; a node that subscribes both lidars must include neither header and name each policy through the option of each port. The guide's example puts the constants and the specialisation in one header,
             which invites it. Nothing here stops the nodes themselves (one process each), and both ports built; the first node that listens to both is where it fails.
Evidence:    g++ -std=c++23 -fsyntax-only with -I ports/hesai_lidar/inc -I ports/livox_hap/inc on a file that includes "hesai_lidar/qos.h" and "livox_hap/qos.h":
             livox_hap/qos.h:29:15: error: redefinition of 'struct hypha::QosOf<sensor_msgs::PointCloud2>'
             hesai_lidar/qos.h:35:15: note: previous definition of 'struct hypha::QosOf<sensor_msgs::PointCloud2>'
             livox_hap/qos.h:41:15: error: redefinition of 'struct hypha::QosOf<sensor_msgs::Imu>'
Proposal:    Say in 10.5 that a port's header keeps its policy constants and puts the QosOf specialisation in the one header of the whole stack, or let the port's TOML table carry the limits of its topic, so that no type trait is needed.

[hypha DOCS] Guide 10.2 says a throw in started() refuses the run with 70; a ConfigError thrown there exits 78
Node:        src/livox_hap_node.cpp:initSdk (throws hypha::ConfigError from started())
ROS 1 use:   a device library that cannot be initialised with the configuration it was given (the SDK binds sockets to the host address of the file)
hypha today: guide 10.2: "started(hypha::Node&) runs after every check, just before the run. ... Throw to refuse the run (70)." The exit-code table of the same section: ConfigError and ParameterError are 78, "any other exception is 70".
             application_node.h exitCodeFor(): a ConfigError outside the run phase is kExitConfiguration, the phase "started" included.
Impact:      Nothing breaks; the port wants 78 for a host address that is not the machine's (a supervisor must not restart it) and gets it, against the sentence that says 70. Which of the two sentences holds had to be found by the test.
Evidence:    ctest livox_ros_driver2_node_startup_nohost (LIVOX_TEST_HOST_IP=192.0.2.77, a documentation address no interface has) expects exit 78 and passes; the log: the SDK's `bind failed`, `Create detection socket failed.`, then `[ERROR] [hypha] node failed in started: hypha: the SDK did not initialise: check host_net_info; its log says why`, exit 78 (run by hand).
Proposal:    "Throw to refuse the run: a ConfigError is 78, anything else 70."

[hypha GAP] ugly: "at least one of these optional outputs" is checked by hand in setup()
Node:        src/livox_hap_node.cpp:setup (three lines after the three advertise calls)
ROS 1 use:   xfer_format picks the one message type of livox/lidar: PointCloud2 or CustomMsg, and the node always publishes it
hypha today: an output that a deployment may leave off is `optionalTopic` (guide 10.3); nothing says that one of several must stay on. All three optional outputs off is a valid node that does nothing (as hesai_lidar found for its seven).
Impact:      The port throws ConfigError when neither cloud output has a topic, so that a file with both empty is refused at start (test livox_ros_driver2_node_startup_nooutput, exit 78) instead of running with nothing to publish. Three lines, and the rule is not in the TOML manifest.
Evidence:    startup_nooutput passes with the check; with it removed the node would start and idle (read, not run).
Proposal:    A way to declare a group of optional ports of which one is required.
```

## Not finished

- **A real HAP.** Everything above is against the simulated one. The timing of a real lidar (its motor, its 10 s to sampling, its clock and gPTP), the push messages, the status and fault codes, a refusal of a command, a lidar that disappears and comes back
  (not run), and the 200 Hz IMU of a real Tx (the T1 has none; by reading, `EnableLivoxLidarImuDataCallback` then returns on its null response) were not run.
- **`xfer_format` 2 (PCL), several lidars in one process, `multi_topic`, the other lidar models, multicast, the ROS 2 side, rosbag output, the SDK's log and upgrade paths**: not ported (Decisions).
- **A comparison with the ROS 1 node**: not done (no ROS in the container for this port; no `compare/livox_hap`). The stamps differ from ROS's by the rounding of its double (up to about 240 ns).
- **`hypha launch`** with the unit file was not started; **`hypha top`** was not run (interactive).
- **A lidar's refusal of a setting** is acknowledged as upstream does it (UPSTREAM.md); nothing in the port changes that, and no test pins it.
- **Frames before the lidar is sampling** are dropped; with a real HAP's start-up of up to 10 s the first frames of a run come only after the lidar has acknowledged every setting.

## Tests

All 23 run in the builder container, each in a bus domain of its own (`hypha_add_test`) and, for those that use the UDP ports of the SDK and the simulator, under one ctest resource lock
(the ports are fixed: 56000, 57000, 58000). The node tests run the simulator and the node as processes and receive from the node on the bus. A node test runs 5 to 13 s: the SDK searches for a lidar once a
second, finds it, configures it (about 2.5 s in all), the simulator's motor takes 300 ms, and the stream runs at a wall pace of 1 ms a packet (five times slower than the lidar, so that a busy host does not overflow the SDK's socket;
the frames follow the stamps, not the pace). The one case at the lidar's own pace is marked below.

| Test (ctest name) | What it shows |
|---|---|
| `livox_hap_driver_EveryFrameOfTheStreamArrivesWithItsPointsAndStamp` | 3000 packets: 6 frames, each of the width the stamps cut (471 packets, once 470), the stamp of each exactly the stamp of its first packet (ns), `height 1`, `point_step 26`, `frame_id`, `is_dense`; the points of the frames add up to the points of the packets they cut; no sequence missing at the subscriber; the node logs `hand-over: 0 messages dropped`; exit 0. Printed: `6 frames of 45216 to 45216 points received, 271200 points in all, of 288000 sent` (the rest is in the frame the stamps had not yet cut) |
| `..._EveryFrameOfAStreamAtTheRateOfTheLidarArrives` | **the lidar's own pace** (4,708 packets a second): 25,000 packets by default, 141,240 (30 s) in the performance run: every frame arrives, with its width and stamp; nothing missing at the subscriber of the cloud or of the IMU; nothing dropped by the hand-over. Printed in the performance run: `299 frames of 141240 packets sent, all received with their width; points sent 13559040, imu sent 6000, imu received 6000` |
| `..._EveryPointOfAFrameIsWhatTheSimulatorSent` | all 45,216 points of the fourth frame: x, y, z in meters (as the float of `mm / 1000.0`), reflectivity, tag, line (index in the packet mod 6), time (`double` of the nanosecond) |
| `..._TheLowDataTypeArrivesInMeters` | `pcl_data_type = 2`: the 16 bit centimeters of the packets arrive as meters |
| `..._TheCustomMessageCarriesTheSameFramesWithOffsetTimes` | `[ports.outputs.custom_points]`: the same frames as `livox_ros_driver2/CustomMsg`: `timebase`, `point_num`, `lidar_id` (low byte of 127.0.0.2), the offset time of each point from the time base, its values; no cloud is published |
| `..._EveryImuSampleArrivesWithItsStampAndValues` | 3000 packets of the stamps' time hold 128 IMU samples at 200 Hz: all arrive, each with its stamp (exact ns), its frame id and its gyro and acceleration values |
| `..._TheLidarIsConfiguredAsTheParameterFileSays` | what the simulator saw: the destinations of points and IMU (this host, port 57000 and 58000), data type 1, scan pattern 1 and blind spot 120 from the file, the attitude (24 zero bytes), work mode 1 (normal), IMU on |
| `..._ACommandThatIsNotAcknowledgedIsSentAgain` | the acknowledgements of the data type and the pattern are not sent: the node logs `set data type timeout, ... try again...` and the same for the pattern, a second after the commands, sends both again, gets the acknowledgement, and every frame comes (the simulator streams 2.5 s after the work mode) |
| `..._UnsynchronisedPointsAreStampedWithTheClockOfTheHost` | type of time 0: every frame is stamped between the start and the end of the run, the points of the frames are all but the last period of the host's clock of the packets sent, nothing dropped |
| `..._ALidarOfAnotherAddressIsNotPublished` | the lidar is at 127.0.0.2, the file names 127.0.0.9: the node logs `found lidar not defined in the user-defined config`, publishes no cloud and no IMU sample |
| `..._AFrameAboveItsBoundIsRefusedAndTheNodeRunsOn` | `max_points_per_frame = 1000`: the publisher refuses each frame, the log says `/livox/lidar not sent: TooLarge`, no cloud arrives, the node runs on and ends with 0 |
| `..._ANodeWaitingForItsLidarReportsItsStateAndEndsOnTerminate` | no simulator: `~/state` arrives, the node still runs after two searches for a lidar, SIGTERM ends it with status 0 in under 5 s (1.1 s by hand), nothing published |
| `..._TerminateEndsTheNodeWhileItStreams` | SIGTERM while frames flow: exit 0 in under 5 s, no frame after it. By hand, in three rounds: the node ended 0.08, 0.15 and 1.14 s after SIGTERM while streaming, and 1.09 to 1.14 s while waiting for a lidar (the SDK's search thread sleeps a second between two searches, and its uninit joins it) |
| `livox_hap_conversion_test` (12 cases) | below the SDK: the packet bytes into points (high and low data types, the extrinsic rotation and translation, the line of each point, the time of each point), into frames (the synchronised rule over five frames; the host's clock for an unsynchronised lidar; a packet with no point, one cut short and one that lacks bytes), and into messages (the seven fields and their offsets, the exact stamp, the custom offsets, the IMU, a stamp after 2106 is an error) |
| `livox_hap_handover_test` (8 cases) | order across kinds, depth per kind, the drop and its count, a burst of packets keeps the IMU sample, stop and drain, a stop wakes the worker, a push from another thread, zero depth refused |
| `livox_hap_config_test` (2 cases) | the shipped `config/livox_hap.toml` reads to the values of the upstream `HAP_config.json`; `toSdkConfig` of it is the HAP part of that JSON, text for text |
| `livox_ros_driver2_node_startup_{missing,malformed,badvalue,unread,noip,nooutput,nohost}` | exit 78: no file, a file that is not TOML, `publish_freq = 0.0`, a key nothing reads, a lidar address that is no address, no topic for any cloud, a host address that is not this machine's (the SDK cannot bind it) |

**Fault injection** (not part of the port): five deliberate faults were put into a scratch copy of the sources, one at a time, and the tests that should see them were run: the line of a point changed from `i % 6` to `i % 4`
(the conversion test and `EveryPointOfAFrame...` failed; the other node tests passed), the stamp of a cloud one nanosecond late (the conversion test and two node tests failed, the IMU test passed), the length rule of a synchronised
frame removed (all four failed), the acknowledgement that sets `is_sampling_` removed (the node tests failed after 44 s without a frame; the conversion test passed), and the hand-over's push made a no-op (the node tests failed, the conversion test passed).
The script is `build/mutate.sh` in the repository's ignored build directory; it is not part of the port.

Exact summary of the last run (clean build directory, the container, `scripts/in-container.sh livox_hap`):
`100% tests passed, 0 tests failed out of 23`, `Total Test time (real) = 97.04 sec`; the run before it, which also ran the performance script, ended with the same line and `Total Test time (real) = 96.58 sec`. The port's files compile with `-Wall -Wextra -Wpedantic` and no warning; the 39 warnings of the build are the SDK's own (the `-Wc++20-compat` of its bundled `fmt` and the `rapidjson` pragma notes).

## Performance

Command: `scripts/in-container.sh livox_hap bash /repo/ports/livox_hap/test/performance.sh 30` (the script is `ports/livox_hap/test/performance.sh`; the results below are what it printed, kept in `build/in-container/livox_hap/performance/`).

**Input.** The simulator at the rate of a HAP: 452,000 points a second in packets of 96, one every 212.4 us (4,708 a second), and an IMU sample every 5 ms (200 Hz), from `livox_hap_simulator --pace-ns=212400` (the default). The rate is the SDK2 wiki's, HAP protocol
section 2.3 ("Data frequency 452kHz", N = 96; its IMU row says 200kHz, a typo for 200 Hz): neither the driver's tree nor the SDK2's has a rate (`grep` in UPSTREAM.md). Two passes of 30 s sampled, each with its own simulator and node: `sync` (the lidar
stamps its points, type of time 1) and `nosync` (type 0: the node stamps them on arrival and cuts frames by its clock).
**Load.** The host (macOS) load average was 6.68 / 6.49 / 7.97 before the run and 7.25 / 8.57 / 8.79 after; the Docker VM (10 CPUs) 2.10 / 3.25 / 2.23 at the start of the first pass and 1.54 / 2.91 / 2.17 at the second, 1.54 / 2.59 / 2.11 at the end,
with other agents' work running on the host: **every number is preliminary.** The numbers are of the build before the licence headers were put on the derived files and the test of `publish_imu_` was moved ahead of the IMU conversion in `onLidarPacket` (no change of behaviour); the clean build and the 23 tests were run again after them. An earlier run of the same script (a host load of 3.96 / 9.14 / 12.71 before it) gave the same figures within a few percent (10 % median CPU, 0.44 ms median).

| Number | Value (sync pass, then nosync) | Tool |
|---|---|---|
| input rate | `packets_sent=219352` in the run of the simulator (46.6 s): 4,708 a second; the 141,240 packets of the last case in 30.0 s | the simulator's summary |
| output rate | `average rate: 10.000 Hz` (window of 21 frames; the intervals 0.0988 to 0.1011 s) and, nosync, `10.000 Hz` (0.0963 to 0.1036 s); the IMU `200.004 Hz` and `200.014 Hz` (the shortest and longest interval of the IMU, 0.2 ms and 14.5 ms, are the simulator's pacing, not the node's: it sleeps between packets and sends the samples that fall due in between) | `hypha topic hz /livox/lidar --window 20`, `hypha topic hz /livox/imu --window 200` |
| frame | mean size 1,175,299 bytes (and 1,175,289), 11.7 MB/s; 45,120 points (8 of the 40 frames printed) or 45,216 (32) | `hypha topic bw /livox/lidar`; `echo -p` |
| samples lost | **none**: in the 30 s stream at the lidar's rate, 299 of 299 frames arrive with the width and stamp their packets give them (a packet lost anywhere between the simulator's socket and the publisher would be a frame of another width), `missingSequences()` of the cloud and of the IMU subscriber is 0, 6,000 of 6,000 IMU samples, the node's `hand-over: 0 messages dropped`. In both passes the node's last line is `hand-over: 0 messages dropped`; of the 40 frames printed in the sync pass, 0 of 40 differ from the frames the stamps cut | the test `EveryFrameOfAStreamAtTheRateOfTheLidarArrives`, `Subscriber::missingSequences()`, the node's log line, `test/frames_report.py` |
| input to output | the simulator's send time of the last packet of a frame to the frame's send stamp, n = 40 of 40: sync min 0.39, **median 0.45, p90 0.93, max 2.90 ms**; nosync min 0.39, **median 0.45, p90 1.69, max 6.58 ms**. The earlier run: 0.41 / 0.44 / 0.82 / 2.28 ms (sync) | `--send-times` of the simulator (`clock_gettime(CLOCK_REALTIME)` before each `sendto`), against column `%time` of `hypha topic echo -p /livox/lidar --count 40`; both UTC host time, `test/frames_report.py`; the first packet of a frame is found from its stamp (sync) or from the x of its first point (nosync) |
| CPU | sync: median 10 %, max 15 %; nosync: median 13 %, max 18 % of one core of the process, once a second for 31 s, with `hz`, `bw` and `echo -p` subscribers running | `compare/sample_process.sh` (`/proc/<pid>/stat`) |
| memory | resident 22 MB at the first sample, 20 MB at the last (sync); 21 MB and 21 MB (nosync); 6 threads, of which two carry the load (5.6 % and 3.3 % of a core averaged over the thread's life) | same, `ps -L` |
| shared memory | the cloud topic's data segment is a file of 72,831,846 bytes (28 slots of 2.6 MB), the IMU topic's 1,121,723; the rest are connection files of 63 KB and 37 KB | `ls -l /dev/shm` |
| `~/state` | `callbacks_invoked: 24, callback_failures: 0, slow_callbacks: 0, log_lines_dropped: 0` | `hypha topic echo /livox_lidar_publisher/state --count 1` |

What is not measured, and why. The time before the simulator's `sendto` and after the frame's send stamp (the receive in the subscriber) is not in the number; the number includes the loopback UDP, the SDK's receive thread, its callback, the hand-over, the worker's conversion of the packet, the
frame cut, the message and the copy into shared memory. A lidar adds the network and its own clock; the simulator's sleeps add jitter to the "send time" (it takes the time before the call). `hypha top` is a terminal view; it was not run, so its DROP column and `hypha node info` (which printed only the pid and the executable)
are not evidence for the loss. There is no tool for the time between an input and the output of one node (the finding of hesai_lidar, #232: here the simulator's log of send times and `echo -p` did it, and `echo -p` of one frame is 1.2 million columns).

**Sizing of the cloud topic (Hypha issue #241): what the docs told, and what had to be worked out.** The docs say: a variable-size message is growable unless the publisher or its policy names its largest (`cpp-api.md` section 4, `maxPayloadDynamic`), "sizing an image or
cloud pool is the developer's job" (the same section, `examples/large_payload`); a policy of 1 to 256 publishers, subscribers and a `maxDepth` of at most 1024 sizes the topic (section 7, guide 10.5); and, in `engineering-traps.md` only, the pool: slots = (subscribers + 3 reserved) x (`maxDepth` + 2) + 1 + loans, each
slot `104 B + payload`, with 649 slots for the `default` policy. No word says how many bytes a point cloud has. What had to be worked out: (1) the point rate, which neither source tree states: 452,000 points a second, from the SDK2's wiki, giving 45,200 points
at the default 10 Hz and 904,000 at the 0.5 Hz the driver allows; (2) a point of this driver's cloud is 26 bytes and a point of its custom message 19 (upstream's `LivoxPointXyzrtlt` and `CustomPoint`); (3) a frame is longer than its period: 471 packets of 96 are 45,216 points at 10 Hz,
and an unsynchronised frame that the clock cuts late holds the period's points plus those of the delay: 1.18 MB measured as a cloud (`topic bw`: 1,175,299 bytes), 0.86 MB as a custom message; (4) a bound that holds the frame the largest publish frequency of the file makes
and refuses anything stranger: `max_points_per_frame = 100_000` (2.2 frames at 10 Hz, 1,024 bytes for the header and the field names, 2.6 MB a slot), which is the one value of the TOML to change with `publish_freq` (452,000 / `publish_freq`, plus the margin). The
policy `livox_cloud` has 2 subscribers and depth 3, so that a consumer that is slow by two frames loses frames without the pool growing; the pool is then (2 + 3) x (3 + 2) + 1 + 2 loans = 28 slots, 28 x 2,601,128 = 72.8 MB, and the segment found in `/dev/shm` is 72,831,846 bytes. With the `default` policy the same publisher would reserve 649 slots, 1.69 GB of address space for the same topic, (a bounded publisher says `may need <n> bytes` only when its full pool exceeds the free `/dev/shm`: `engineering-traps.md`).
The IMU is sized the other way: `livox_imu`, 4 subscribers, depth 256 (upstream's queue of 256) and a first slot of 512 bytes for a message of about 320: (4 + 3) x (256 + 2) + 1 + 2 = 1,809 slots of 616 bytes, 1.11 MB; the file is 1,121,723 bytes.
