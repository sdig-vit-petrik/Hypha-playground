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

## Port queue

Batch 2 (Hypha `f8572bf`): `twist_mux` and `imu_filter_madgwick` re-ported, `velodyne_driver` new.

Next, in order: `diagnostic_aggregator` (settles the diagnostics-publisher finding), a Livox
driver and a Hesai driver (owner's request, 2026-11-26; each needs its vendor SDK checked:
licence, whether it builds without ROS and on this machine), a GNSS NMEA driver (owner's request; the usual
`nmea_navsat_driver` is Python, which the guide does not cover, so the candidates are the
C++ `nmea_comms` for serial and TCP sentences, or `ublox`), `robot_localization`.
Waiting: `map_server` (native services, Hypha #132; SDL 1.2 image library not available
here), `socketcan_bridge` (Linux only).

## Batch 2 (Hypha `f8572bf`)

| Report | Finding | Decision | Hypha issue |
|---|---|---|---|
| twist_mux | an ApplicationNode input has no age verdict (BLOCKER) | accepted, raised to P1 | #206 |
| twist_mux | ugly: one functor per input, bind passes the message only | accepted | #213 |
| twist_mux | no recipe for N subscriptions from a list; port names unique per direction | accepted | #205 |
| twist_mux | second Node refused; queue size 1; checked publish(); diagnostics | duplicates | #208, #210, #213, #217 |
| imu_filter_madgwick | ugly: stamp matching pairs only within one step (half the outputs lost) | accepted, raised to P2 | #207 |
| imu_filter_madgwick | StepHarness leaves optional ports disabled | accepted | #215 |
| imu_filter_madgwick | tf2::convert; perStep(2); which time step restarts; own transform at the same stamp | accepted | #205 |
| velodyne_driver | invalid [log] table or node name exits 70 (DEFECT) | reproduced, accepted | #216 |
| velodyne_driver | no diagnostics publisher (third port) | accepted as a decision to take | #217 |
| velodyne_driver | a worker blocked in its read cannot be stopped | accepted as a guide row | #205 |
| velodyne_driver | ugly: no RosTime from seconds or nanoseconds | accepted | #213 |
| velodyne_driver | ugly: replay pacing is a hand-written sleep | rejected: pacing a file replay is the driver's own logic | |
| velodyne_driver | comments of removed glue; tf_prefix; growable payload bound; startup_exit_code.cmake not installed | accepted | #205 |

Owner decisions asked by the ports, not taken here: `silence_ms` = 1000 for the IMU and the
magnetometer; no output on a missing or stale IMU.
