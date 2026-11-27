# autoware_voxel_downsample: port report

Upstream: `autowarefoundation/autoware_core` tag `1.10.0`, commit `384bcd47e6d2fd21e5954a915153aa5303b34a53`
(`ports/autoware_voxel_downsample/UPSTREAM.md`). Scope: the voxel grid filter of
`sensing/autoware_downsample_filters` (core: `faster_voxel_grid_downsample_filter`,
`voxel_grid_downsample_filter`) and its node `voxel_grid_downsample_filter_node`.

**Status: all six steps done** (steps 1 to 6 of the brief), with the decisions of the owner
(`tl::expected` to `std::expected`, the vendored iterator, the PCL-to-Eigen swap, the QoS mapping).
`scripts/build.sh autoware_voxel_downsample` exits 0 and ctest passes 12 of 12. The checklist
(section below) has two boxes open: the launch unit and the logged snapshot of `~/introspection`.

## Findings

[hypha BLOCKER] The SDK ships no PointCloud2 field accessor. Fixed by Hypha pull request #269: the SDK ships `sensor_msgs/point_cloud2_iterator.hpp`, and the port no longer carries a copy (issue #242)
Node:        `src/voxel_grid_downsample_filter/faster_voxel_grid_downsample_filter.cpp:17` (include), `:89-92`, `:133-136` (`PointCloud2ConstIterator`), `:164-167` (`PointCloud2Iterator` in `copy_centroids_to_output`)
ROS 1 use:   the field iterators of the ROS 2 `sensor_msgs` package (`point_cloud2_iterator.hpp`: `PointCloud2Iterator`, `PointCloud2ConstIterator`, `PointCloud2Modifier`)
hypha today: `.sdk/include/sensor_msgs/` holds the message headers (`PointCloud2.h`, `PointField.h`, ...) and no iterator. `docs/cpp-api.md:186-187` names the ROS 2 type only. The hesai port writes its cloud with `memcpy` (`ports/hesai_lidar/src/to_ros_msg.cpp:88-100`). Issue #242: "sensor_msgs: no PointCloud2 iterator and no addPointField" (open, checked with `gh issue view 242`)
Impact:      the core cannot read its points without the iterator, and writing an accessor in the port would be the replacement PORTING.md forbids. The port used to vendor the ROS 2 header unchanged (`third_party/sensor_msgs/`, removed once the SDK's header built and passed the tests; history in `UPSTREAM.md`). The port now takes the header from the SDK.
Evidence:    before the vendoring, `faster_voxel_grid_downsample_filter.cpp:17:10: fatal error: 'sensor_msgs/point_cloud2_iterator.hpp' file not found`. After it: `scripts/build.sh autoware_voxel_downsample` exit 0; the upstream test binary `[  PASSED  ] 6 tests.`
Proposal:    ship the companion headers (the iterator and `addPointField`) with the SDK, as #242 proposes.

[hypha DOCS] The guide has no row for a third-party C++ type that the logic names; the port changes `tl::expected` to `std::expected` (token edits)
Node:        `src/voxel_grid_downsample_filter/voxel_grid_downsample_filter.hpp:20, :44`; `voxel_grid_downsample_filter.cpp:48, 58, 67, 70, 75, 86`
ROS 1 use:   none (`tl_expected` is a header-only result type that Autoware uses; not ROS)
hypha today: the guide's section 5 covers `tf2/LinearMath` (copy with licence) and Boost. PORTING.md: a third-party library is found with `find_package`; when not installed, say so and do not install it. `tl-expected` is in Homebrew and not installed here
Impact:      the core could not build. The owner chose the C++23 token edit `tl::` to `std::` (`std::expected` has the same `has_value`, `value`, `error` names). It is a change to logic lines outside section 5, counted in `METRICS` (`logic_changed`), and marked with `// hypha port:` comments
Evidence:    `brew list --versions tl-expected` prints nothing; `ls /opt/homebrew/include/tl_expected` gives "No such file or directory"; the unchanged core stopped at `tl_expected/expected.hpp: file not found`
Proposal:    section 5 row: a C++23 standard type replaces a third-party result type of the same names.

[hypha DOCS] The core includes PCL and `pcl_conversions` only to get Eigen; the guide has no row for a logic file whose include names a ROS package
Node:        `src/voxel_grid_downsample_filter/faster_voxel_grid_downsample_filter.hpp:18-20`
ROS 1 use:   none. Eigen arrives through a ROS package (`pcl_conversions`) that is not on this Mac; the core calls no `pcl::` name (grep: 0)
hypha today: guide section 5 has no row for dependency includes; section 2.1 keeps logic lines. Eigen 5.0.1 and PCL 1.15.1 are installed; `pcl_conversions` is not (`ls /opt/homebrew/include | grep -i pcl_conv` prints nothing)
Impact:      the unchanged core does not compile. The owner chose the example's first patch hunk (`upstream/patches/autoware_downsample_filters.patch`): `<Eigen/Core>` instead of the three PCL-related includes, and `point_cloud2.hpp` instead of `point_cloud2.h`. The port has no PCL dependency
Evidence:    `clang++ -std=c++23 -fsyntax-only` on the unchanged file: `faster_voxel_grid_downsample_filter.hpp:19:10: fatal error: 'pcl_conversions/pcl_conversions.h' file not found`
Proposal:    the guide names the edit: an include of a ROS package that only supplies Eigen becomes `<Eigen/Core>`

[hypha DOCS] The migration guide does not say how a ROS 2 name (`sensor_msgs::msg::PointCloud2`) is reached; the generator is documented in `features.md` and `cpp-api.md`
Node:        `voxel_grid_downsample_filter.hpp:22,32-33`; `faster_voxel_grid_downsample_filter.hpp:20,37-38`; `voxel_grid_downsample_filter.cpp:74`
ROS 1 use:   the core is ROS 2 code (`<sensor_msgs/msg/point_cloud2.hpp>`, `sensor_msgs::msg::...`)
hypha today: guide section 5 keeps the ROS 1 names (`<sensor_msgs/Imu.h>`) and has no row for ROS 2 names. `docs/features.md:185` and `docs/cpp-api.md:186-192` name `hypha_generate_ros2_headers(<target> PACKAGES ...)`
Impact:      the port's CMake calls the generator; the guide's Step 4 does not show it
Evidence:    `hypha_generate_ros2_headers(voxel_ros2_headers PACKAGES sensor_msgs std_msgs)` configures and builds the port. The generated `sensor_msgs/msg/point_cloud2.hpp` is `namespace msg = ::sensor_msgs;` over the SDK's type. A `static_assert(std::is_same_v<sensor_msgs::msg::PointCloud2, sensor_msgs::PointCloud2>)` in `test/test_voxel_downsample_step.cpp` compiles.

ugly: one type, two spellings (the answer to the owner's question 4): they are the same type, so nothing crosses by copy
Node:        the core spells it `sensor_msgs::msg::PointCloud2`; the node and the tests spell it `sensor_msgs::PointCloud2` (the SDK's name, the guide's section 5 form)
ROS 1 use:   not ROS
hypha today: the generated alias is a namespace alias, so both names are one type (static_assert above). The node passes the SDK's spelling to `Arrivals` and `Output`, and the core's shared pointer is the same type
Impact:      the port reads with two spellings of one type in two files. Reads badly; forced by the core's names. No copy of the cloud is made for the name
Evidence:    the static_assert (compiles); `build/generated/ros2/sensor_msgs/msg/point_cloud2.hpp` of the probe

[hypha GAP] No best-effort setting: the upstream subscription `SensorDataQoS().keep_last(3)` is mapped to the queue depth of the input, and the guide has no row for it
Node:        `voxel_grid_downsample_node.cpp` (port); upstream `voxel_grid_downsample_filter_node.cpp:36-37` (publisher, `SensorDataQoS().keep_last(max_queue_size_)`), `:45-47` (subscription, same)
ROS 1 use:   a ROS 2 sensor-data policy: best effort, keep the last N. ROS 1 has no QoS; `queue_size` is the nearest term
hypha today: `.sdk/include/hypha/qos.h:46-62` has `name`, `publishers`, `subscribers`, `maxDepth`, `maxPayloadDynamic`, `initialPayload`; `grep -rn -i reliab .sdk/include/hypha` finds nothing. `docs/features.md:242`: "a queued port drops its oldest work". `perStep(n)` is the queue (guide, "Queue sizing")
Impact:      the port cannot state "best effort". It keeps the input's queue as `perStep(max_queue_size)` and the policy `cloud` with `maxDepth` 3. Whether a late reader loses samples in the policy's pool is not checked against best effort; the run shows no input drop at 10 Hz (table below)
Evidence:    `qos.h` (the policy), `state.csv` (`inputs0.dropped` 0 in both runs)
Proposal:    a guide row: "SensorDataQoS / best effort: no equivalent; perStep(n) is the queue; the loss policy is queue-oldest-first"

[hypha DOCS] A cycle's trigger is set in `setup()`, not before `start()`; a test that calls `start()` alone is refused
Node:        `inc/autoware_voxel_downsample/voxel_grid_downsample_node.h`; `src/voxel_grid_downsample_node.cpp` (`setup`); `test/test_voxel_downsample_bus.cpp`
ROS 1 use:   a subscription that runs the callback (trigger)
hypha today: `docs/cpp-api.md` 5.4: "`setTrigger(port)` before `start()` adds an `Arrivals` port to the triggers". `runNode` calls `setup(node)` before the cycle starts (`application_node.h:216`), so the trigger is set there
Impact:      the bus test first failed with the message below; the test now calls `cycle.setup(node)` before `cycle.start(node)`, as `runNode` does
Evidence:    `hypha: cycle 'voxel_downsample_test': InvalidArgument: cycle 'voxel_downsample_test' is refused: it has neither a rate nor a trigger`
Proposal:    say in 5.4 that a trigger is set in `setup()` and that a test calls `setup()` before `start()`

[hypha GAP] No step-time distribution: `~/state` gives the last and the largest step, and no tool gives a median or a percentile
Node:        the cycle of `voxel_grid_downsample_filter` (`~/state`, `cycles[]`: `last_step_nanos`, `max_step_nanos`)
ROS 1 use:   the callback duration (rosbag, `rostopic` none; a profiler)
hypha today: `hypha top` shows the last and the largest step per cycle (`docs/tools.md`, the node details). `hypha load` measures its own probe workers, not a node
Impact:      the median and p99 of the step time are not measured. The port reports the once-a-second samples of `last_step_nanos` (a sample, not a distribution) and the CPU per step (below)
Evidence:    `state.csv` of the runs: `cycles0.last_step_nanos` once a second, n=23
Proposal:    a per-cycle histogram or quantiles in `CycleState`

[hypha GAP] No tool gives the input-to-output time of large messages; `hypha topic echo -p` cannot be used for it
Node:        the input and the output topics (`~/input`, `~/output`)
ROS 1 use:   the time from a message to its response (a latency tool; `rostopic delay` is ROS 1)
hypha today: `hypha topic echo -p` (`hypha topic echo --help`: "one CSV row for each message") decodes each message to text, so a 1.6 MB cloud becomes a 100,000-point row. In a first run (not the measurement) the input and output echoes captured 12 of 200 inputs and 13 outputs, and only 2 pairs matched by stamp
Impact:      the input-to-output time was measured in the source's own subscriber instead (`voxel_source.cpp`: now minus the output's stamp at arrival); the node is not instrumented
Evidence:    first run: `input.csv` 12 rows, `output.csv` 13 rows, 2 pairs. Measurement: `source.txt`
Proposal:    `hypha topic delay <topic>` for the time from a sample's stamp to its arrival, without decoding the payload

[hypha DOCS] A subscriber of an unbounded topic gets an INFO line per topic, and cannot state the largest message it accepts
Node:        the input `~/input` of `voxel_grid_downsample_filter` (no bound by its publisher); the node's own `~/state` and `~/introspection`
ROS 1 use:   no payload limit (ROS 1 serialises any size)
hypha today: the guide's section 4 has `maxPayloadDynamic` on an output only. The log: "topic '/voxel_grid_downsample_filter/input' has a growable payload; its later segments are not checked against /dev/shm, and an undersized /dev/shm can stop the process with SIGBUS"
Impact:      the publisher of the input (the source) names its bound (`maxPayloadDynamic(points*16 + 4096)`), and the log is quiet for the input; the node's own reports still log it. The port's `cloud_max_bytes` bounds its output only
Evidence:    the node log of the first smoke run (before the source named its bound): the INFO line for `/voxel_grid_downsample_filter/input`; the same line for `/state` and `/introspection` in every run
Proposal:    a subscriber option to name its largest message, checked against the publisher's bound

[hypha DOCS] `hypha topic hz` and `hypha topic bw` failed once on the output with status 13 (RESOURCE_LIMIT), and worked in the later runs
Node:        `hypha topic hz /voxel_grid_downsample_filter/output` and `bw` (the measurement script)
ROS 1 use:   `rostopic hz` and `rostopic bw` (any subscriber)
hypha today: `hypha_ffi.h:161`: status 13 is `HYPHA_STATUS_RESOURCE_LIMIT`. The output's policy admits two subscribers (`qos.h`, `subscribers = 2`). In the first run the output had three subscribers (an echo, `hz`, `bw`); in runs A and B the `hz` and `bw` tools and the source (three) worked. Not reproduced
Impact:      unknown. The first attempt's `hz.txt` was overwritten by the next run; the measurement uses runs A and B
Evidence:    `hz.txt` of the first attempt: "subscribe failed for '/voxel_grid_downsample_filter/output' (status 13)". `hz.txt` of run A: `min 0.0366s max 0.1765s`; of run B: `min 0.0673s max 0.1629s`
Proposal:    the policy's subscriber count, and a status text that names it

ugly: the port copies each cloud once per step, because the core takes a shared pointer and a cycle sample is a reference
Node:        `src/voxel_grid_downsample_node.cpp`, `step()`: `std::make_shared<const PointCloud2>(sample)`
ROS 1 use:   the callback gets `ConstPtr` (no copy, the middleware gives a pointer)
hypha today: `Arrivals::samples()` gives `std::span<const M>` (`cycle_arrivals.h:124`); a message in shared memory is not a shared pointer
Impact:      one copy of 1.6 MB per cloud, inside the step. Its share of the step time is not separated (no tool, no instrumentation); the step's CPU is 12.6 to 13.3 ms per cloud (measurement)
Evidence:    `step()` of the port; `samples()` in the SDK header

ugly: the copied upstream code reads an empty cloud through undefined behaviour (in the vendored iterator, not in Hypha)
Node:        `third_party/sensor_msgs/include/sensor_msgs/impl/point_cloud2_iterator.hpp:259` (the constructor calls `data.front()` on an empty vector), reached from `faster_voxel_grid_downsample_filter.cpp:89` (`get_min_max_voxel`)
ROS 1 use:   not ROS
hypha today: not a Hypha matter. The vendored file is the ROS 2 file, unchanged
Impact:      the step test `AnEmptyCloudIsFilteredAsTheCoreFiltersIt` passes in a plain build, because the reference is a null binding that a plain build does not check
Evidence:    scratchpad build of the core with `-fsanitize=undefined -fno-sanitize-recover=all`, filter of a 0-point cloud: `runtime error: reference binding to null pointer of type 'const unsigned char'` at `point_cloud2_iterator.hpp:259`, stack through `faster_voxel_grid_downsample_filter.cpp:89`. Upstream's own tests have no empty-cloud case
Proposal:    upstream: guard the empty cloud before the iterators (in `filter()`)

ugly: the queue depth is set twice: the TOML range (1 to 3) and the policy's `maxDepth` in `qos.h`
Node:        `voxel_grid_downsample_node.h` (`range(1, 3)`); `qos.h` (`maxDepth = 3`)
ROS 1 use:   a queue size, any integer
hypha today: `perStep` above the policy's `maxDepth` is refused when the port is constructed (`options.h:236`). A deeper queue needs a new policy header
Impact:      a deeper queue than 3 needs both a header change and a range change. The range and the depth are named in two files
Evidence:    `qos.h`; the TOML range in the node header

## Step 1: inventory

Upstream `sensing/autoware_downsample_filters/` (line counts, `wc -l`): core `voxel_grid_downsample_filter.{hpp 53, cpp 94}` and `faster_voxel_grid_downsample_filter.{hpp 93, cpp 184}` (424); node `voxel_grid_downsample_filter_node.{hpp 68, cpp 73}` (141); test `test/test_voxel_grid_downsample_filter.cpp` 229 (6 `TEST`s); parameters `config/voxel_grid_downsample_filter_node.param.yaml` 6.

Dependencies of the core: Eigen (types), `tl::expected`, the ROS 2 `sensor_msgs` names and iterators. PCL is named but not called. No Autoware utility library is in the core. The node uses `autoware_utils_debug` and `autoware_utils_system` (`.hpp:29-31`).

Node, by reading: an rclcpp node named `VoxelGridDownsampleFilter`. Parameters (`.cpp:27-30`): `voxel_size_x/y/z` (double, cast to float) and `max_queue_size` (int64). Input `input` (`sensor_msgs/PointCloud2`, `SensorDataQoS().keep_last(max_queue_size)`, one callback per message, `.cpp:45-47`). Output `output` (same policy, `.cpp:36-37`), published with `published_time_publisher_->publish_if_subscribed(...)` (`.cpp:68`). `stop_watch_ptr_` and `debug_publisher_` (`.hpp:52-53`) are never used in the `.cpp`, so they are dead members. No tf. An invalid cloud is logged as an error and dropped (`.cpp:61-64`).

Dependency check: `brew list --versions pcl eigen` gives `pcl 1.15.1_8` and `eigen 5.0.1`, with CMake packages at `/opt/homebrew/Cellar/pcl/1.15.1_8/share/pcl-1.15/PCLConfig.cmake` and `/opt/homebrew/Cellar/eigen/5.0.1/share/eigen3/cmake/Eigen3Config.cmake`. PCL is installed, so the PCL stop did not apply. Nothing was installed.

## Decisions

- **Target:** a triggered `hypha::CycleNode`. `setTrigger(input)` in `setup()`, no `rate_hz` (guide Step 2, the row for a subscription whose callback does work for each message; `cpp-api.md` 5.4, "Triggered cycles").
- **Input `input`:** `Arrivals<PointCloud2>` with `perStep(max_queue_size)`, `max_queue_size` 3. The upstream policy `SensorDataQoS().keep_last(3)` is a queue, not a last value, and the callback does work for each cloud, so it is not `Latest` (guide Step 2). The queue is the input's `perStep`, as the guide's "Queue sizing" says. `silence_ms` 1000: upstream had no age limit; the choice is 1 s, to confirm.
- **Output `output`:** `Output<PointCloud2>` with `maxPayloadDynamic(cloud_max_bytes)`, `cloud_max_bytes` 4,000,000 (a key the upstream node did not have, added as hesai does; the bound holds 250,000 points of 16 bytes).
- **Stamp and frame:** the output's header is the input's (the core sets `output.header.stamp = input->header.stamp`, `voxel_grid_downsample_filter.cpp:89`, and the faster filter copies the header, `faster ... .cpp:70`). The node does not use `time.stamp` for the output, as the brief asks.
- **QoS:** one policy `hypha::Qos cloud` in `qos.h`: publishers 1, subscribers 2, maxDepth 3, the same numbers as the hesai cloud policy. `QosOf<sensor_msgs::PointCloud2>` is the policy of the type.
- **Parameters:** `voxel_size_x/y/z` read with `required<double>(key, constraints::positive())`; `max_queue_size` with `range(1, 3)`; `cloud_max_bytes` with `range(1, 2^30)`. A refused value is 78 (startup test).
- **Dropped:** `published_time_publisher_` (the autoware_utils debug publisher of the processing time; no Hypha counterpart); the dead members `stop_watch_ptr_` and `debug_publisher_`; `rclcpp::QosOverridingOptions` (ROS parameter overrides); the `PCL_MAKE_ALIGNED_OPERATOR_NEW` macro.
- **Topics and names:** `[node] name = "voxel_grid_downsample_filter"` (the upstream node's class name); `~/input` and `~/output` (the upstream relative names, resolved under the node name).
- **Logs:** the upstream error text, `HYPHA_LOG_ERROR("[input_callback] {}", ...)`.

## Guide section 9 checklist, with evidence

- [x] Logic files have no diff, except the edits of section 5. Open edits: 11 logic lines (the `tl::` and PCL edits, `METRICS` `logic_changed=11`, listed in `UPSTREAM.md`). The owner accepted them.
- [x] No file was reformatted; the core files are the upstream bytes plus the marked edits. Comments of the core are kept.
- [x] Every test that existed before exists and passes: `test_voxel_grid_downsample_filter` (6 of 6, unchanged file).
- [x] The step has tests for usable, stale and never-arrived inputs, positive and negative: `AUsableCloudIsSentAsTheCoreFiltersIt`, `AUsableCloudAtTheLimitIsSentAndOneAfterItIsNot` (stale after the limit), `AnInputThatNeverArrivedSendsNothing`; negatives `ACloudWithoutIntensitySendsNothing`, `ACloudWhoseDataDoesNotMatchItsSizeSendsNothing`. 7 gtests pass.
- [x] No ROS 1 header, `ros::` name or catkin call remains: `grep -rnE '#include <ros/|ros::|catkin' ports/autoware_voxel_downsample ...` exits 1. ROS 2 names remain (`sensor_msgs::msg::`, the generated aliases and the vendored iterator), as the findings above say.
- [x] Every topic comes from `[ports.inputs.<name>]` or `[ports.outputs.<name>]`: the node holds no topic string (`grep` of the source).
- [x] Every tuning value comes from the TOML file, with range or positivity checks (`hypha::constraints`).
- [x] Every input port has a `silence_ms`: `input` 1000 (a choice, see Decisions).
- [x] No input has an age limit besides `silence_ms`.
- [x] The response to each missing or stale input is explicit: no output (`step()` sends nothing, the test cases above). **Not approved by the owner.**
- [x] `main` only calls `hypha::runNode`.
- [ ] The logged snapshot shows the expected topics and period: the node log shows the input "never arrived", "usable" and "stale" messages with the right topic and silence (the output of the runs). The `~/introspection` snapshot was not read. **Open.**
- [x] Step 7 was done on the bus, and its results are recorded: the bus test (1 gtest) and the measurement runs below; the negative start checks (8 refusals and the usage line). `state.csv` shows the three input verdicts (0, 1, 2: the log has never arrived, usable and stale) and the node states 0 (`INPUTS_USABLE`) and 2 (`DEGRADED`). The ROS comparison is not done (no ROS system).
- [ ] A `hypha launch` unit and an installed TOML file exist: the TOML is installed by CMake (`config/`); no launch unit written. **Open.**
- [x] Every blocker, gap, defect and documentation fault found is reported in the form above; the BLOCKER is carried by the port (its open issue is #242).

## Tests and build

`scripts/build.sh autoware_voxel_downsample` (with `HYPHA_DOMAIN=port_autoware_voxel_downsample`): exit 0, no compiler warnings.

```
100% tests passed, 0 tests failed out of 12
```

| ctest entry | Binary | gtests or checks |
|---|---|---|
| `test_voxel_grid_downsample_filter` | upstream unit test, unchanged | 6 (`[  PASSED  ] 6 tests.`) |
| `voxel_downsample_step_test` | `StepHarness` of the node | 7 (`[  PASSED  ] 7 tests.`) |
| `voxel_downsample_bus_test` | the started cycle on the bus, simulated time: two clouds in, two outputs, equal to the core's result, stamp and frame kept, no output lost | 1 |
| `autoware_voxel_downsample_startup_{missing,badvalue,queue,bound,text,unread,malformed,nofile}` | exit 78 for each refused file | 8 |
| `autoware_voxel_downsample_startup_usage` | two arguments: the usage line, exit 2 | 1 |

The step test covers an empty cloud (the output equals the core's, width 0), the fields (six kept; `return_type` and `channel` zero in the output, as the centroid writes x, y, z and intensity only).

## Measurement (step 5)

Command: `test/performance.sh 20 10 100000` (20 s, 10 Hz, 100,000 points, host time, `HYPHA_DOMAIN=port_autoware_voxel_downsample`). The results are in `build/autoware_voxel_downsample/performance` and `summary.py` prints them. Two runs; the host is shared (10 logical CPUs; load average 40 to 30 at the starts, 33 to 27 at the ends; the brief says the numbers are rough).

| | Run A | Run B |
|---|---|---|
| Load average at start, end | 40.5, 33.5 | 30.3, 26.8 |
| Clouds sent (source; 20 s at 10 Hz requested) | 187, 0 refused | 187, 0 refused |
| Clouds received at the source's subscriber | 187 | 187 |
| Input to output (source's stamp to arrival), median / p99 / max (ms) | 17.4 / 86.8 / 129.1 | 15.6 / 72.5 / 77.1 |
| Node steps (cycle counter at the last sample) | 191 | 192 |
| Input drops, output drops, missed periods, overruns | 0, 0, 0, 0 | 0, 0, 0, 0 |
| Largest step, the node's counter (ms) | 126.5 | 67.3 |
| Last step, once-a-second samples: median / max (ms) | 12.1 / 76.8 | 10.9 / 26.4 |
| Node CPU, share of one core over the run | 12.3 % (2.54 s CPU in 20.7 s) | 11.7 % (2.42 s in 20.7 s) |
| CPU per step | 13.3 ms | 12.6 ms |
| Node resident memory (min to max) | 4.8 to 47.2 MiB | 7.9 to 50.9 MiB |
| Output size (bandwidth tool, mean) | 1,360,818 bytes | 1,360,818 bytes |

Reading: the node keeps up with 10 Hz on this host (no drops, no missed periods, median input-to-output 16 to 17 ms). The source sent 187 clouds in 20 s, so it ran at 9.35 Hz: its loop runs the node's callbacks for the period (`runFor`), which overshoots. The first attempt (not in the table) used `topic echo -p` on both topics, which decoded every cloud and loaded the host: it dropped 33 of 200 clouds at the input and had load 50 to 64; it is not a measurement of the node. `hz` and `bw` of runs A and B are in `hz.txt` and `bw.txt`. "Step time median and p99" are not available from a tool (finding); the CPU per step is the cumulative CPU time over the steps counted.

## Where I stopped

Nothing stopped the port. Open at the end: the logged `~/introspection` snapshot (a checklist box, not read), and the `hypha launch` unit (not written). Three decisions remain for the owner: the response to a missing or stale input (no output, not approved); the `silence_ms` of 1000 ms (a choice, no upstream value); and the queue depth, which is fixed at 3 by the policy (finding above).

Files in the port: `CMakeLists.txt`, `config/autoware_voxel_downsample.toml`, `inc/autoware_voxel_downsample/{qos.h,voxel_grid_downsample_node.h}`, `src/{voxel_grid_downsample_node.cpp,autoware_voxel_downsample.cpp}`, `src/voxel_grid_downsample_filter/*` (core, edited as listed), `test/*` (the step, bus, start-up and upstream tests, `voxel_fixtures.h`, `voxel_source.cpp`, `performance.sh`, `summary.py`), `UPSTREAM.md`, `METRICS` (`upstream_lines=565`, `glue_removed=141`, `glue_added=255`, `logic_changed=11`, `agent_model=claude-haiku-5-5`). Nothing under `/Users/vitpe/git/Hypha` was written; nothing committed or pushed; `metrics/ports.csv` not written; `ports/mrs_trackers` not touched.
