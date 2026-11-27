# Triage

One line per finding. Accepted issues go under the Hypha milestone "UX improvements".
DOCS and DEFECT findings are reproduced and filed directly; GAP and BLOCKER findings are
decided here, and a rejection names the rule that rejects it.

## Batch 1 (Hypha `3cdcdb3`): hello_cycle, twist_mux, imu_filter_madgwick, map_server

| Report | Finding | Decision | Hypha issue |
|---|---|---|---|
| hello_cycle | getting-started.md test snippet needs find_package(GTest) | accepted | #204 |
| twist_mux | hand-written `main`, no `~/state` for a plain node | accepted: `ApplicationNode` + `runNode` exist, the guide's §10.9 hides them | #179 |
| twist_mux | publishes on any of N inputs, so no cycle and no freshness verdict | accepted | #206 |
| twist_mux | no diagnostics publisher | open: wait for `diagnostic_aggregator` | |
| imu_filter_madgwick | tf2/LinearMath not in the SDK | accepted as a guide row, not as SDK content | #205 |
| imu_filter_madgwick | no synchroniser for imu + mag | accepted as a decision to take | #207 |
| imu_filter_madgwick | waiting TF lookup | rejected: lookups never wait (Hypha #91); the node holds or drops | |
| imu_filter_madgwick | dynamic_reconfigure | rejected: parameters are read once, by design | |
| imu_filter_madgwick | guide maps the synchroniser to a step-time match, PORTING.md forbids it | PORTING.md was stricter than the guide; folded into #207 | #207 |
| imu_filter_madgwick | silence_ms with no known rate | accepted | #205 |
| imu_filter_madgwick | no row for ConstPtr, boost::shared_ptr, callback mutex | accepted | #205 |
| imu_filter_madgwick | stamp helpers exist but section 5 does not name them | accepted | #205 |
| map_server | service request and reply need an identifier; ROS srv types cannot keep their definition | accepted: evidence added | #132 |
| map_server | SDK ships no srv definitions; nav_msgs cannot be declared again | accepted: same issue | #132 |
| map_server | guide does not say how a plain node serves a request and a reply | accepted | #205 |
| map_server | plain node publishes no ~/state, ~/introspection | accepted: duplicate of twist_mux | #179 |
| map_server | Step 6 offers StepHarness for callbacks; it runs cycle steps only | accepted | #205 |
| map_server | no row for ros::Time::waitForValid() | accepted | #205 |
| map_server | publish() is [[nodiscard]], kept logic lines warn | accepted | #205 |

Not Hypha: `map_server` does not configure here because SDL 1.2 and SDL_image are not
installed; `imu_filter_madgwick` does not link until the tf2 row of #205 is decided.

## Fix order

1. #179 (plain nodes start with `runNode`): two of three ports hit it; no new API.
2. #204 and #205 (documentation): cheap, and each row removes a guess for a lower-tier agent.
3. #206 (any-input trigger): after 1, so the re-port of `twist_mux` measures it alone.
4. #207 and #132: decisions first.

## Batch 1, `twist_mux` (report arrived last)

| Finding | Decision | Hypha issue |
|---|---|---|
| a plain Node judges no input age (BLOCKER) | accepted: the node belongs in a cycle | #206 |
| no diagnostics publisher | open: wait for `diagnostic_aggregator` | |
| a plain Node has no node report | accepted | #179 |
| queue_size 1 has no counterpart | accepted as a decision to take | #210 |
| a second Node is refused once a parameter file is loaded (DEFECT) | reproduced, accepted | #208 |
| a refused port table exits 70 from a plain main (DEFECT) | accepted: test case added | #179 |
| guide rules disagree for run-time ports | accepted | #205 |
| ApplicationNode missing from the guide; checklist against §10.9; StepHarness | accepted: duplicates | #179, #205 |
| Step 7 item 3: topic list shows only topics that publish | accepted: evidence added | #178, #205 |
| time arithmetic, Duration::toSec, boost types have no row | accepted | #205 |
| publish() is [[nodiscard]] | duplicate | #205 |
| default-constructed Node fails without saying why | reproduced, accepted | #209 |
| two inputs of different types share one port table | accepted | #209 |

## Batch 3 (ports built against the SDK of `f8572bf`; Hypha develop moved to `de52cd7` meanwhile)

| Report | Finding | Decision | Hypha issue |
|---|---|---|---|
| diagnostic_aggregator | no measure of the input-to-output time of a node | accepted | #232 |
| diagnostic_aggregator | arrays cannot sit in a table list; no scalar-or-list reader; `param validate` passes a file the node refuses | accepted as a decision to take | #234 |
| diagnostic_aggregator | what an aggregator needs; `~/state` cannot feed it | evidence added | #217 |
| diagnostic_aggregator | queue of 32 per step against ROS 1000 (1044 dropped at 100 Hz) | accepted as a guide row: `perStep` for one period | #205 |
| diagnostic_aggregator | per-name staleness of one topic has no port limit | rejected: the per-item timeout is the aggregator's logic | |
| diagnostic_aggregator | ugly: an item's age starts at the step that reads it | accepted as a guide row (the send time accessor) | #205 |
| diagnostic_aggregator | ugly: no assertion macro; WARN_COND; MODULE_INIT in a header; an unread key; list readers | accepted | #205 |
| diagnostic_aggregator | ugly: constructors stamp with the placeholder clock under simulated time | evidence added | #213 |
| hesai_lidar | publishing from a thread the node does not own; ugly: its own hand-over class | accepted as a decision to take | #233 |
| hesai_lidar | no sizing rule for a cloud of unknown point count; `fromSec`; `config().ignore()` | accepted | #205, #213 |

| nmea_comms | ugly: a blocking device write inside a subscriber callback | evidence added | #233 |
| nmea_comms | an ApplicationNode's state cannot show that its device is absent | evidence added | #121 |
| nmea_comms | no one-of constraint for a value from a short list | evidence added | #234 |
| nmea_comms | no bus tool reports how many samples a subscriber lost | evidence added | #232 |
| nmea_comms | no endpoint shutdown; `ros::shutdown()` row; ignored SIGINT of a background job; retry loop | accepted | #205 |
| nmea_comms | ugly: one subscriber and a registry of connections | rejected: follows from "no endpoint shutdown", which is the guide row above | |

Not Hypha: the Hesai SDK does not build on macOS arm64 (`htobe32`, `TCGETS2`, `CBAUD`); the
port moves to the Linux container. Owner decision asked by `diagnostic_aggregator`: the
response to a missing or stale `/diagnostics` (the port ignores the verdict, as ROS does).

## Batch 4 (the SDK of an integration branch: develop `de52cd7` plus #226 and #230)

`twist_mux` re-ported as a multi-trigger cycle: no blocker, 18 tests (the three upstream
cases on the bus), one table per input, no clock comparison in the node.

| Report | Finding | Decision | Hypha issue |
|---|---|---|---|
| twist_mux | an optional input with no limit cannot be declared; a trigger needs a limit of at most an hour; a ROS timeout of 0.0 | accepted as a decision to take | #238 |
| twist_mux | in host time the output's stamp is not the trigger sample's stamp (DEFECT) | accepted: docs or code, to be pinned by a test | #239 |
| twist_mux | ugly: a port table cannot be enumerated | evidence added | #234 |
| twist_mux | no tool gives the input-to-output time | third port to derive it by hand | #232 |
| twist_mux | ugly: an idle advisory input logs WARN at each change of judgement | accepted | #209 |
| twist_mux | verdict of an unsupervised input before its first sample; the run-time form of the tags; timeout 0.0 | accepted | #205 |

Owner decisions asked by the port: a parse error of the input list exits 78 (upstream kept
going with fewer inputs); a priority out of range is refused (upstream clamped); the
response to a stale input (no output, as upstream); velocity timeout 0.0 as 3600 s.

### The Hesai driver, finished in the Linux container (Sonnet)

One `ApplicationNode` fed by the vendor SDK's thread: 19 of 19 tests in the container,
10 Hz clouds of 1.66 MB, 1.4 ms median from the SDK callback to the published frame,
nothing dropped. The capture is synthetic (PandarXT-32, 1500 packets).

| Finding | Decision | Hypha issue |
|---|---|---|
| large messages: no policy, no sizing rule; the default pool would be 1.17 GB | accepted | #241 |
| ugly: no PointCloud2 iterator and no addPointField in sensor_msgs | accepted | #242 |
| `Time::fromSeconds` loses up to 256 ns (DEFECT) | accepted, to be confirmed by a test | #243 |
| ugly: its own hand-over class; publishing from a foreign thread | what a hand-over must offer, added | #233 |
| an application counter has nowhere to go | evidence added | #121 |
| no tool gives the input-to-output time; echo cannot print the send stamp alone | fourth port | #232 |
| `started()` must not block; the no-ports start-up test with optional outputs; `fromSec` | accepted | #205 |

Vendor SDK notes (not Hypha) are in `ports/hesai_lidar/UPSTREAM.md`.

### The Livox HAP driver (`livox_ros_driver2`, Livox-SDK2), in the Linux container (Sonnet)

Never run against a real HAP: tested against a simulated HAP that speaks the SDK2 protocol
(discovery, commands with acknowledgements, point and IMU packets) through the unchanged
SDK. 23 of 23 tests; at the lidar's rate (452 000 points a second) 10 Hz clouds of
1.18 MB and 200 Hz IMU, 0.45 ms median from the last packet of a frame to its
publication, nothing dropped in 30 s.

| Finding | Decision | Hypha issue |
|---|---|---|
| one policy per message type: the policy headers of two lidar ports cannot be in one translation unit | accepted: limits belong to a topic | #241 |
| the same hand-over class a second time | evidence added | #233 |
| guide 10.2: a `ConfigError` in `started()` exits 78, not 70; "at least one optional output" by hand | accepted | #205 |
| cloud sizing; no PointCloud2 iterator; no input-to-output tool; no place for a counter | also seen in hesai_lidar | #241, #242, #232, #121 |

Vendor SDK notes (not Hypha) are in `ports/livox_hap/UPSTREAM.md`.

### robot_localization, the EKF node (Haiku for the core, Sonnet for the node)

A rate cycle with N queued inputs from configuration, the transform output, 2D mode and
both 225-number matrices: 12 of 12 ctest entries (upstream's `test_filter_base` and
`test_ekf` unchanged, 10 interface tests as step tests, 23 step cases, 9 bus tests, 7
start-up cases). Of 1667 upstream logic lines in the node, 1113 are unchanged, 234 changed
mechanically and 320 dropped. The Haiku agent stopped at the 3354-line glue file.

| Finding | Decision | Hypha issue |
|---|---|---|
| StepHarness cannot feed a cycle's Transforms port; a step cannot clear its buffer | accepted | #248, #213 |
| a `perStep` above the limit exits 70, not 78 | accepted, to be confirmed by a test | #249 |
| port tables cannot be enumerated (four lists of input names) | third port | #234 |
| no rule for a timer plus queued inputs; no expiry for a transform hold; `angles`, tf2 beyond LinearMath, `_nodelay`, `queue_size`, `setup()` in a bus test | accepted | #205 |
| no input-to-output tool | sixth port | #232 |
| StepHarness leaves optional ports disabled | fixed in pull request #237 | #215 |

Owner decisions asked by the port: the start is refused (78) for non-unique frame names,
an input with no update variable, and a matrix of the wrong length, where upstream logged
and went on; the response to a stale input (upstream's: the filter predicts on).

### Replay fidelity, found while fixing

| Finding | Decision | Hypha issue |
|---|---|---|
| a `Latest` input counts a superseded eviction as a loss | capture half in draft #246; held until the drain is decided | #222 |
| a loss of an input's first frames in the transport is not counted, and cannot be told from a late joiner | reproduced, not fixable by a rule; options recorded | #247 |
| both point at draining the inputs on every `/clock` under replay | design note in progress | #222, #247 |

## Hypha changes from this loop

Merged: #204, #179, #198, #205 (two passes), #216, #219, #206 (the multi-trigger cycle).
Ready for the owner's merge: #226 (a trigger step's arrivals on host time, #207), #230 (port-table keys, #220), #235 (clippy in the image, #131), #236 (a second Node, #208). #237 (the step harness and optional ports, #215), #240 (a triggered step's output stamp, #239), #244 (three messages, #209). Drafts for the owner's decision: #245 (two input types on one topic), #246 (replay evictions).
Not planned: #224 (one clock); in its place #227 (clock domains as types), #228, #229.
Filed and open: #132, #178, #207, #209, #210, #213, #217, #222, #227, #228, #229, #231, #232, #233, #234, #238, #241, #242, #243.

## Port queue

Batch 2 (Hypha `f8572bf`): `twist_mux` and `imu_filter_madgwick` re-ported, `velodyne_driver` new.
Batch 3: `diagnostic_aggregator` (ported), the Hesai driver (ported in the Linux container), `nmea_comms` (ported: 14 of 14 tests, both nodes `ApplicationNode`s).

Next, from `reports/vet-drivers.md`:
- **Livox HAP** (owner, 2026-11-26: the HAP must be supported): `livox_ros_driver2` with
  Livox-SDK2. The first-generation driver, the only one with a file replay, does not cover
  the HAP. The second has no replay path, so a test without the lidar needs a recorded
  capture of a HAP or a simulated source of the SDK2 protocol.
- **Hesai:** `HesaiLidar_ROS_2.0` (its SDK has no ROS includes and reads pcap itself).
- **GNSS NMEA:** `nmea_comms` (C++, NMEA text over serial and TCP; it does not decode
  sentences into fixes and has no LICENSE file).
- `robot_localization`.

Waiting: `map_server`
(native services, Hypha #132; SDL 1.2 image library not available here; buildable in the
`ros:noetic` container), `socketcan_bridge` (Linux only; buildable in a container).

## ROS 1 comparison of `robot_localization` (Hypha `e92bcf7`, host load below 4)

No fault found in the port. Report: `reports/compare/robot_localization.md`.

- Real time: ROS 1 against the port lies inside the band of each node against itself.
- Lockstep on simulated time, 900 updates: the port is bit-identical to its repeat; against ROS 1
  at most 5.7e-7 m, all of it the conversion of a time to double seconds (5e-15 with a small
  start time).
- Node CPU 1.7 % against 4.9 % (paced), 4.4 % against 10.4 % (full); memory about 10 MB against 13 MB.
- Unexplained, kept in the report: the port's step starts jitter more (3.9 to 4.4 ms against
  1.2 to 1.3 ms standard deviation), and one stall of about 1 s at host load 5 to 6 that did
  not recur in five later runs.

Filed: #252 (a clock driver's first step publishes before a participant has joined, lost
silently), #253 (`Time::seconds()` one unit in the last place off). Also from this round: #243
fixed in pull request #250; #249 settled by documentation and tests in #251.

## Re-pin to Hypha `develop` `43e16a8` (2026-11-27)

The first pin on merged Hypha since the local integration build: `develop` now holds #226, #230,
#235, #236, #237, #240, #244, #250 (with #254), #251 and #257. The seven native ports rebuilt and
passed unchanged: hello_cycle 1/1, twist_mux 2/2, imu_filter_madgwick 2/2, velodyne_driver 7/7,
diagnostic_aggregator 5/5, nmea_comms 14/14, robot_localization 12/12 (ctest entries). The two
container ports and the ROS comparisons are not yet re-run on this pin.

## `arena_camera` (Hypha `43e16a8`, Sonnet; against a test double, no SDK, no camera)

The LUCID camera driver (`arena_camera_ros` v1.5) as a thread-owning `ApplicationNode`. The Arena
SDK is proprietary and was not available: the port calls the Arena API as upstream does and builds
against a test double written from the call sites (`ports/arena_camera/test/fake_arena/`).
**Nothing has run against the real SDK or a camera.** 30 ctest entries pass (rebuilt and re-run by
the triage). Blockers: 0. At 30 Hz with the simulated camera: 5 MP mono8 2.6 % of a core, 5 MP
rgb8 (15 MB) 5.5 %, no frame lost; publish 0.44 and 1.28 ms at the median (two copies per frame).

Filed: #263 (a worker has no rate, sleep or wait that ends at the stop), #264 (no exit 78 for a
configuration fault found after start), #265 (`sensor_msgs` without `image_encodings.h` and
`distortion_models.h`; no calibration reader). Evidence added to #241 (sizing), #255 (the copy),
#121 (device conditions), #205 (guide rows).

Dropped, for the owner: seven setter services and `set_camera_info` (#132), two actions,
rectification, `image_transport` plugins; bad parameters refuse the file (exit 78) where upstream
reset them. When the SDK arrives: build with `ARENA_SDK_ROOT`, write a hardware smoke test, and
check the five assumptions the test double decided (listed in the report).

## `autoware_voxel_downsample` (Hypha `43e16a8`, Haiku; the first native Autoware node)

The voxel grid downsample filter of Autoware 2.1.0 as a triggered `CycleNode`; the core copied
with marked edits (`tl::expected` to `std::expected`, PCL includes to Eigen), upstream's unit
test unchanged, 6 of 6. 12 ctest entries pass (re-run by the triage). The agent stopped at the
two blockers first, as briefed, and went on after the decisions. With 100,000 points at 10 Hz
(host load 30 to 40): no cloud dropped, input to output 16 to 17 ms at the median, 12 to 13 ms
of CPU per step.

Blocker: the SDK shipped no PointCloud2 field accessor (#242): fixed in Hypha pull request #269
(the companion headers); the port carries the header until the next pin. Evidence added to #232
(no step-time distribution, no input-to-output tool for large messages), #255 (one copy of
each cloud per step: the core takes a shared pointer, the cycle hands a reference), #205 (guide
rows: the ROS 2 name route, SensorDataQoS, a third-party type such as `tl::expected`, an include
that only supplies Eigen, `setTrigger` belongs in `setup()`).

Noted: upstream reads an empty cloud through undefined behaviour in the ROS iterator
(`data.front()` on an empty vector); `hypha topic hz` failed once with RESOURCE_LIMIT while
other tools watched the topic (the observer slots).

## `mrs_trackers` (Hypha `43e16a8`, Sonnet; the first native MRS plugins)

`NullTracker` and `LineTracker` as plain classes behind a small `Tracker` interface, hosted by a
minimal triggered `CycleNode` (not a port of `ControlManager`). 17 ctest entries pass (re-run by
the triage). **Reference comparison:** upstream's `line_tracker.cpp`, built unchanged on the
example's shim for the test only, and the port give the same `TrackerCommand` over 3,140 steps
with 13 events: largest difference 0 (and the test is sensitive: one changed parameter differs
in 1,539 rows; ticking after the read instead of before fails at the first goto).

Decided for the MRS ports: plugins are plain classes in one process, built from a typed config
struct, chosen by name in the TOML; `update()` gets a small step context (time now, transforms
later) so that signatures do not change when controllers arrive; a plugin's own timer is a
`Ticker` polled at the start of `update()` (anchored grid, a count of periods, none on the first
call) until Hypha has a second rate (#267).

Evidence added: #267 (what `Ticker` needed), #132 (what the real interface needs: answers,
deferred answers), #205 (`advisory` against `unsupervised` for an input that may never arrive,
`ros::Time::now()` in a plugin is the step's time, a manager-hosted plugin, `mrs_msgs` in 19
groups against one flat directory), #232 (latency by hand again), #248 (`StepHarness` does not
run `setup()`; from reading).

## `mrs_controllers` (Hypha `43e16a8`, Sonnet; the FailsafeController and the `Controller` interface)

`FailsafeController` as a plain class behind `Controller`, the twin of `Tracker`; the complete
`ControlOutput` in one shared header. 23 ctest entries pass (re-run by the triage); the tracker
port still passes 17. **Reference comparison** against upstream's source on the example's shim:
194,400 steps over 3 headings and 9 output modalities, 857,310 numbers: largest difference
8.67e-19, traced to the last bit of `Duration::seconds()` (nanos/1e9) against the shim's
`toSec()` (nanos*1e-9); with the shim's formula the difference is 0.

Decided: `Controller` keeps upstream's two entries (`updateActive`, `updateInactive`); the next
MRS step is ONE `control_manager` node hosting trackers and controllers (a `ControlOutput` is a
C++ value and cannot cross the bus without loss and a step of lag); the shared headers
(`Result`, `StepContext`, `Ticker`, `ControlOutput`, the `mrs_lib` and tf2 pieces, the
`mrs_msgs` subset) move to one `ports/mrs_common` then.

Filed: a `StepHarness` defect (a `Latest` input's `received()` and `deliveredCount()` never
advance). Evidence added: #234 (no typed reader for matrix parameters), #205 (`toSec()` to
`seconds()` can differ in the last bit; a command port nobody used logs "no publisher" in a
healthy node; `HYPHA_LOG_MODULE_INIT` per translation unit), #267 (Se3Controller needs a loop
that starts and stops and gets the elapsed time), #232.

Upstream bug kept and worth reporting to the MRS group: a `hw_api/orientation` quaternion of
zeros gives a NaN heading and the next `updateActive` throws (`getHeadingSafely` catches
exceptions, `getHeading()` of a zero quaternion throws none).

## Re-pin to Hypha `develop` `851455d` (2026-11-27)

`develop` now also holds #259 (the timed wait), #260 (drain on every turn) and #269 (the
`sensor_msgs` companion headers). All eleven native ports rebuilt clean and pass unchanged
(hello_cycle 1, twist_mux 2, imu_filter_madgwick 2, velodyne_driver 7, diagnostic_aggregator 5,
nmea_comms 14, robot_localization 12, arena_camera 30, autoware_voxel_downsample 12,
mrs_trackers 16, mrs_controllers 22 ctest entries; the two MRS counts are without the reference
comparison, which is built only with `-DMRS_EXAMPLE_DIR`). One MRS bus test missed its sample
count once under load and passed alone.

`autoware_voxel_downsample` dropped its carried point cloud iterator: the SDK's header serves
(12 of 12, upstream's unit test 6 of 6). `arena_camera` keeps its `image_encodings.h`: it is
LUCID's extended copy (`CONFIDENCE16`, `COORD3D_ABC16`, `COORD3D_ABCY16`, with `isMono`,
`bitDepth` and `numChannels` extended for them), not the ROS header.
