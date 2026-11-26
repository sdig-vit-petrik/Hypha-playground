# hesai_lidar: port report

Status: partial. The message package and the hand-over are built and tested. The node and
its manager are not ported: the vendor SDK does not compile on macOS arm64 (UPSTREAM.md,
"Vendor SDK"), and the node cannot link without it. No capture was run, so nothing is
measured.

Upstream: HesaiLidar_ROS_2.0 master 3d54078, SDK 357ff14, ROS 1 side only.

## Target

No node target is chosen yet, because the node is not written. Rule that will decide it
(guide section 10.1, "It owns worker threads"): the vendor SDK owns the driver's threads
(`HesaiLidarSdk::Start` starts `Run` on a `std::thread`, `hesai_lidar_sdk.hpp:210`; `InitThread`
at `:160`), and the node has no timer in source types 1 and 2. The target is therefore an
`hypha::ApplicationNode`, started by `hypha::runNode`.

## Decisions

Written as the node will be, against the upstream lines:

- Subscriptions: none for source types 1 (live) and 2 (pcap). `pkt_sub_` (`ros_recv_packet_topic`,
  source type 3) and `crt_sub_` (`ros_recv_correction_topic`) are not ported: they feed the
  SDK's buffers from ROS callbacks, and the SDK is not built.
- Publishers, one line each (`source_driver_ros1.hpp`):
  - `pub_` (`ros_send_point_cloud_topic`, :129) becomes a `Publisher<sensor_msgs/PointCloud2>`
    owned by a worker, fed by the hand-over (probe 1).
  - `imu_pub_` (:137) becomes a `Publisher<sensor_msgs/Imu>`; its queue depth (200 for pcap or
    packet sources, :135) becomes a policy with `maxDepth = 200` (guide section 10.5).
  - `loss_pub_` (:141) becomes a `Publisher<hesai_ros_driver/LossPacket>`.
  - `ptp_pub_` (:146) and `crt_pub_` (:150) are latched and optional (`optionalTopic`, empty
    topic when `NULL_TOPIC`).
  - `pkt_pub_` (:155) and `every_pkt_pub_` (:159) are optional and off in `config.yaml`.
- Timers: none. The poll loop in `main` (`hesai_ros_driver_node.cc:110-112`, 100 us sleep)
  goes; `runNode` runs until stop. End of a pcap is `hypha::requestStop()` from the SDK
  thread, which guide section 10.6 allows.
- Parameters: every key of `config/config.yaml` becomes a top-level or `[ports.*]` TOML entry,
  read with `config().required` or `optional`. The branches of the source types that are not
  selected are declared with `config().ignore(prefix, reason)` (cpp-api.md section 9).
- Services, TF, diagnostics, dynamic reconfigure: none in scope (probe 4).
- ROS glue dropped: `ros::init`, `NodeHandle`, `advertise`, `subscribe`, `SpinRos1` thread
  (`:170`, source type 3 only), `ros::package::getPath`, the SIGINT handler that calls
  `ros::shutdown` (`hesai_ros_driver_node.cc:48-56`, `runNode` handles SIGINT itself,
  `node.h:112`), and the `rosnode kill rviz` side effect at the end of a pcap
  (`node_manager.cc:89`).
- Time: `ros::Time().fromSec(t)` (`source_driver_ros1.hpp:312,325,340,385`) becomes
  `hypha::toRosTime(hypha::Time::fromSeconds(t))`. The 2038 guard (`:311`, `:339`, `:384`)
  is a ROS 1 limit; its disposition is open.

## Checklist (guide section 9)

- [x] No ROS header, `ros::` name or catkin call remains in `ports/hesai_lidar`. Evidence:
  `grep -rnE '#include <ros/|ros::|catkin' ports/hesai_lidar --include='*.h' --include='*.cpp' --include='*.hpp' --include='CMakeLists.txt'` printed nothing.
- [x] No file was reformatted and no comment was removed. Evidence: `cmp` of each copied
  `.msg` against upstream: identical, including its comment lines (`UdpPacket.msg`).
- [ ] Every test that existed before exists and passes. Upstream has no unit tests: the SDK's
  `test/test.cc` and `test/multi_test.cc` are sample programs and are not built
  (`DISENABLE_TEST_CC`). Nothing to port; box open until the node exists.
- [ ] The step has tests for usable, stale and never-arrived inputs. No step exists yet.
- [ ] Every topic comes from `[ports.*]`. Not written: no node.
- [ ] Every tuning value comes from TOML. Not written.
- [ ] Every input port has `silence_ms`. No input port in source types 1 and 2.
- [ ] The response to a missing or stale input is explicit and approved. Not applicable yet.
- [ ] `main` only calls `hypha::runNode`. Not written.
- [ ] The logged snapshot shows the expected topics and period. Not run.
- [ ] Step 7 was done on the bus. Not run: no node.
- [ ] A `hypha launch` unit and an installed TOML file exist. Not written.
- [ ] Blockers: none is a Hypha blocker. The SDK build failure is a third-party portability
  block, recorded in UPSTREAM.md and not counted as a Hypha finding.

## Probes

### 1. Callbacks from a thread the node does not own

The SDK calls back on its own threads: `Run` (`hesai_lidar_sdk.hpp:210`) calls `MultiSend`
(`:116-130`), which calls `point_cloud_cb_`. The ROS node's `SendPointCloud` publishes from that
thread (`source_driver_ros1.hpp:232`, body calls `pub_.publish`). Guide section 10.6 says one
endpoint belongs to one thread at a time, and that a worker which publishes owns its publisher.

Port design: the SDK callback converts the frame to `PointCloud2` on the SDK thread (no endpoint is
touched) and pushes it into `hesai_lidar::Handover<T>` (`inc/hesai_lidar/handover.h`). One worker,
started in `started()`, pops and calls `send` or `publish` on the publisher it owns. `stop()` runs
in the destructor before the worker is joined. The shape follows `CloudHandover`
(`examples/sensor_pipeline/src/cloud_processor.cpp:91`). The guide's example pushes from the
`run()` thread only, so a push from a foreign thread is a finding below.

Tests: `hesai_handover_test` (6 tests, passing, `--gtest_repeat=50` all pass), including a push
from a `std::thread` that is not the worker's.

Not measured: no SDK, so no real callback rate.

### 2. Large messages

Not measured. No capture, no SDK: frame size (bytes), frame rate, point count per frame and the
topic's start-up log are all unobserved. The docs give the rule (cpp-api.md section 4): a
growable topic unless `maxPayloadDynamic(bytes)` or the policy names the largest message, and
`TooLarge` above it. They give no sizing for a cloud (section 4 and the large_payload example are
about images). No value was chosen, so no policy exists. See finding "Large messages".

### 3. Custom messages

The driver defines five messages: `UdpPacket`, `UdpFrame`, `LossPacket`, `Ptp`, `Firetime`.
They are copied unchanged into `ports/hesai_lidar/msg/` and generated with

```cmake
hypha_generate_messages(PACKAGE hesai_ros_driver MSG_DIR msg DEPENDS std_msgs)
```

The package keeps the ROS name, because the node's logic includes `hesai_ros_driver/UdpFrame.h`
and friends. `build/hesai_lidar/generated/include/hesai_ros_driver/` holds the headers. Field
types, as generated: `Firetime.data` is `std::array<double, 512>`; `UdpFrame.packets` is
`std::vector<UdpPacket>`; `UdpFrame.header` is `std_msgs::Header`; `UdpPacket.stamp` is
`hypha_msgs::RosTime` (the `time stamp` field). `hesai_messages_test` (5 tests) passes.

### 4. Services, TF, diagnostics, dynamic reconfigure

None in scope. Grep over `src/manager/` and `node/hesai_ros_driver_node.cc` for `tf2`,
`ServiceServer`, `advertiseService`, `createTimer`, `ros::Timer`, `ros::Rate`,
`dynamic_reconfigure`, `diagnostic` printed nothing. So there is no service to leave unported
and no comment naming issue #132 is needed. `rosnode kill rviz` (`node_manager.cc:89`) is the
only other ROS call; it is dropped (see Decisions).

## Performance

Not run. The node is not built and there is no capture. Numbers required by PORTING.md (output
rate, input-to-output time, CPU share, resident memory, samples lost) are not available. No
`measure.sh` row was written, and `metrics/ports.csv` was not touched.

## Findings

```text
[hypha DOCS] Publishing from a thread the node does not own: the rule allows serialization but names no mechanism
Node:        ports/hesai_lidar/inc/hesai_lidar/handover.h (the hand-over); upstream SendPointCloud in src/manager/source_driver_ros1.hpp:232 is called on the SDK thread
ROS 1 use:   ros::Publisher::publish from any thread; the driver publishes from the SDK's Run thread
hypha today: guide section 10.6 and cpp-api.md section 12.2: "One endpoint belongs to one thread at a time. A worker thread that publishes therefore owns its publisher, or every access to that publisher is serialized by the application." The hand-over example (examples/sensor_pipeline/src/cloud_processor.cpp:91, CloudForwarder at :424) pushes from the run() thread only.
Impact:      Whether a thread Hypha did not create may call a push or a publish under an application mutex is not stated. The port uses a mutex-guarded queue with one worker owning the publisher; that form is inferred, not confirmed.
Evidence:    build/hesai_lidar_build.log: hesai_handover_test passes, and passes 50 of 50 repeats with a push from a std::thread (ItemsPushedFromAnotherThreadArriveInOrder). No Hypha publisher was ever called from the foreign thread: no SDK, no node.
Proposal:    State in section 10.6 whether a foreign thread may push to a hand-over and whether serialised publish is allowed; or give a hypha::Handover<T> in the SDK.

[hypha GAP] ugly: the port writes its own bounded hand-over class, shaped on an example
Node:        ports/hesai_lidar/inc/hesai_lidar/handover.h:1-83
ROS 1 use:   none; the driver pushes straight from the SDK thread to ros::Publisher
hypha today: no hand-over header in the installed SDK (.sdk/include/hypha has no handover header); only the example class CloudHandover (examples/sensor_pipeline/src/cloud_processor.cpp:91)
Impact:      83 lines of queue code per port that receives from a library's threads. It is untested by the framework and is the only glue class in the port.
Evidence:    ls .sdk/include/hypha | grep -i handover prints nothing; scripts/build.sh hesai_lidar: 2 of 2 tests passed.
Proposal:    A hypha::Handover<T> (bounded, drop-oldest, counted, stop-and-drain) in the SDK, documented beside section 10.6.

[hypha DOCS] Large messages: no sizing rule for a cloud whose point count is not known
Node:        pub_ in src/manager/source_driver_ros1.hpp:129 (advertise<PointCloud2>, queue 10)
ROS 1 use:   a PointCloud2 with no declared size, from a sensor whose points per frame are device- and mode-dependent
hypha today: cpp-api.md section 4 (growable unless maxPayloadDynamic(bytes) or the policy names the largest message; TooLarge above it; "Sizing an image or cloud pool is the developer's job") and section 7 (the example policy sets .maxPayloadDynamic = 8'000'000 for an image). No formula from points to bytes, no initialPayload guidance for a cloud.
Impact:      The port has no maxPayloadDynamic and no policy. The value cannot be chosen without a capture, and the source does not state the point count (vet row 5).
Evidence:    Not reproduced: the SDK does not build, so no frame was produced. The doc lines above are the only evidence.
Proposal:    A worked sizing for a point cloud (points per frame x point size, plus margin) and the consequence of a growable pool at 4096 bytes per sample.

[hypha DOCS] The ROS-to-hypha map has no row for ros::Time().fromSec(double)
Node:        src/manager/source_driver_ros1.hpp:312, 325, 340, 385
ROS 1 use:   a stamp set from a double of seconds since the epoch, four times
hypha today: guide section 4 maps ros::Duration(s) to Duration::fromSeconds(s) and Time::now() to toRosTime(now()); no row for Time().fromSec. The header has hypha::Time::fromSeconds(double) (.sdk/include/hypha_base/time.h:202), which the guide does not name.
Impact:      The port would write toRosTime(Time::fromSeconds(t)) by reading the header, and toRosTime throws outside 1970 to 2106 (guide section 4). The ROS 1 2038 guard in the driver is then a question of logic or glue, not decided.
Evidence:    grep -n fromSec .sdk/... and the guide: no row. Header line above.
Proposal:    Add the row.

[hypha DOCS] Unselected config branches: the guide does not point to config().ignore()
Node:        config/config.yaml (lidar_udp_type, pcap_type, rosbag_type, serial_type); the branch is chosen by source_type in src/manager/source_drive_common.hpp:19,41
ROS 1 use:   a YAML file with four source blocks of which the code reads one
hypha today: guide section 2.3 and section 9: "A parameter key that nothing read stops the node at start." cpp-api.md section 9 (lines 880-884) documents cfg.ignore(keyOrPrefix, reason) for a branch the code does not take. The guide does not name ignore(), and a reader of the guide alone would remove the unselected blocks.
Impact:      None in code yet. The TOML will carry all four blocks, each unselected one marked with ignore().
Evidence:    Doc lines above. Not exercised: the node does not exist.
Proposal:    One sentence in guide section 2.3 pointing to ignore().
```

Not findings: the SDK's failure to build on macOS (`htobe32` in `ptc_1_0_parser.h:84-87`,
`TCGETS2`/`CBAUD`/`TCSETS2` in `serial_source.cc:154,168,178`) is third-party portability, not a
Hypha defect. It is in UPSTREAM.md.
