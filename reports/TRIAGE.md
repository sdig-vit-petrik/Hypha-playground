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

## Hypha changes from this loop

Merged: #204, #179, #198, #205 (two passes), #216, #219, #206 (the multi-trigger cycle).
Open: #226 (draft: a trigger step's arrivals on host time, #207), #230 (port-table keys, #220).
Not planned: #224 (one clock); in its place #227 (clock domains as types), #228, #229.
Filed and open: #132, #178, #207, #208, #209, #210, #213, #215, #217, #222, #231, #232, #233, #234.

## Port queue

Batch 2 (Hypha `f8572bf`): `twist_mux` and `imu_filter_madgwick` re-ported, `velodyne_driver` new.
Batch 3: `diagnostic_aggregator` (ported), the Hesai driver (blocked on macOS, to the container), `nmea_comms` (ported: 14 of 14 tests, both nodes `ApplicationNode`s).

Next, from `reports/vet-drivers.md`:
- **Livox HAP** (owner, 2026-11-26: the HAP must be supported): `livox_ros_driver2` with
  Livox-SDK2. The first-generation driver, the only one with a file replay, does not cover
  the HAP. The second has no replay path, so a test without the lidar needs a recorded
  capture of a HAP or a simulated source of the SDK2 protocol.
- **Hesai:** `HesaiLidar_ROS_2.0` (its SDK has no ROS includes and reads pcap itself).
- **GNSS NMEA:** `nmea_comms` (C++, NMEA text over serial and TCP; it does not decode
  sentences into fixes and has no LICENSE file).
- `robot_localization`.

Waiting: `twist_mux` re-port as a cycle (Hypha #206 merged, #220 pending), `map_server`
(native services, Hypha #132; SDL 1.2 image library not available here; buildable in the
`ros:noetic` container), `socketcan_bridge` (Linux only; buildable in a container).
