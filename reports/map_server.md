# map_server: port report

Status: NOT FINISHED. `scripts/build.sh map_server` exits 1 at configure (SDL 1.2 is not installed,
and neither is SDL_image). Nothing was linked or run. One blocker is open (Finding 1); Finding 2 is a gap that makes it larger.

## Decisions

Target: **plain `hypha::Node`**, with a custom `main` that maps exit codes as guide section 10.9 does.
Rule: guide section 10.1, row "Its callbacks publish on more than one input". `static_map` and
`change_map` both publish (their replies), and `change_map` also publishes `/map` and `/map_metadata`.
The node has no timer, so no rate cycle; it has no single triggering input, so no triggered cycle.

One line per upstream item:

- `ros::ServiceServer` `static_map` (GetMap): subscribe `[ports.inputs.static_map_request]` (`/static_map/request`),
  callback `onGetMapRequest` (glue: copies the request, calls the unchanged `mapCallback`, sets
  `request_id`, publishes), and advertise `[ports.outputs.static_map_reply]` (`/static_map/reply`).
  Blocked: see Finding 1.
- `ros::ServiceServer` `change_map` (LoadMap): `[ports.inputs.change_map_request]` and
  `[ports.outputs.change_map_reply]`, callback `onChangeMapRequest`, same pattern. Blocked: Finding 1.
- Publisher `map` (OccupancyGrid, latched, queue 1): `[ports.outputs.map]`, topic `/map`, `hypha::latched`.
- Publisher `map_metadata` (MapMetaData, latched): `[ports.outputs.map_metadata]`, topic `/map_metadata`, `hypha::latched`.
- Timers: none in upstream; none here.
- Parameter `~frame_id` (default "map"): top-level `frame_id`, `required<std::string>` (value "map" in the TOML).
- Argument `argv[1]` (the map.yaml path): top-level `map_file`, `required<std::string>`. The TOML file is now argv[1].
- Argument `argv[2]` (deprecated `<image> <resolution>` form): no hypha form. `runNode`-style start takes
  one argument (guide 2.3); `main` passes `res = 0.0`, so the deprecated branch is not taken.
- Parameters `negate`, `occupied_thresh`, `free_thresh` (read only by the deprecated branch): top-level keys
  with the same defaults, `optional`. Unreachable in this port.
- `ros::Time::now()` (two lines in `loadMapFromValues`): `hypha::toRosTime(hypha::now())` (guide section 5).
- `ros::Time::waitForValid()`: removed (glue). Its comment is kept. See Finding 6.
- `ROS_INFO`/`WARN`/`ERROR`/`DEBUG`: `HYPHA_LOG_*` with `{}` formats.
- `ros::spin()`: `node.run()`; `ros::init` and `NodeHandle`: `hypha::Node node("map_server", argv[1])`.
- Class `MapServer` moved from `main.cpp` to `include/map_server/map_server_node.h` so that
  `test/rtest_map_server.cpp` can include it (same reason guide 4-5 gives for a cycle class). Method bodies unchanged.
- `exit(-1)` on a failed map load in the constructor: kept (logic). A failed map at start exits 255, not 78.
- Service type `nav_msgs/GetMap`, `nav_msgs/LoadMap`: `map_server_msgs/GetMap`, `map_server_msgs/LoadMap`,
  each with a `request_id` field added (Finding 1). Token edits in `image_loader.h`, `image_loader.cpp`,
  `test/utest.cpp`: the output type name only.
- Stale and never-arrived input tests (guide section 9): not applicable. A plain node judges no freshness
  (cpp-api.md 5.1); the request inputs have no `silence_ms`; upstream has no age check. No tests were added for it.

Logic classification (for `logic_changed`): the two `ros::Time::now()` lines and the type-name tokens are
section 5 edits. No other logic line changed.

## Checklist (guide section 9)

- [x] Logic files have no diff except the edits of section 5. Evidence: `diff` of upstream `main.cpp` against
  `map_server_node.h` + `main.cpp` shows 66 deleted and 165 added lines, all glue except the two `ros::Time::now()`
  lines (section 5). `image_loader.h`: 2 changed lines, `image_loader.cpp`: 1 changed line (type name token).
- [x] No comment removed; no file reformatted. Evidence: every upstream comment is present. One changed text:
  the commented-out `metadataSubscriptionCallback` names `ros::SingleSubscriberPublisher`, a ROS type that is
  gone, so its text now reads `SingleSubscriberPublisher& pub) // ROS 1 type: no hypha equivalent`. The comment
  "To make sure get a consistent time in simulation" is kept, though the `waitForValid` it described is gone (Finding 6).
- [ ] Every test that existed before exists and passes. Exists: `utest.cpp` (4 tests) and `rtest.cpp`'s 4 cases
  (re-expressed in `test/rtest_map_server.cpp`). Passes: **not run**. The gtest needs `image_loader.cpp`, which needs SDL_image.
  The rtest needs the node linked, which needs the same loader.
- [ ] Step has tests for usable, stale and never-arrived inputs. Not applicable to a plain node (see Decisions).
  Left open for the owner to decide.
- [x] No ROS header, `ros::` name or catkin call remains. Evidence: `grep -rnE '#include <ros/|ros::|catkin' ports/map_server --include='*.h' --include='*.cpp' --include='*.hpp' --include='CMakeLists.txt'` prints nothing (exit 1).
- [x] Every topic comes from `[ports.inputs.<name>]` or `[ports.outputs.<name>]`. Evidence: `main.cpp` and the header name ports only; literal topics appear only in the test client of `rtest_map_server.cpp`.
- [ ] Every tuning value comes from the TOML file with a range check. Values come from TOML; no range check
  is applied to `occupied_thresh` and `free_thresh` (deprecated branch, unreachable; upstream checked nothing either).
- [N/A] Every input port has a `silence_ms`: the two request inputs are plain subscriptions, see Decisions.
- [x] No input has an age limit besides `silence_ms`. The node has no age check (upstream had none).
- [ ] The response to each missing or stale input is explicit and approved. Upstream had no rule for a missing or stale
  request, and none was chosen. **Ask the user** whether a request should get an answer when the map is not loaded.
- [ ] `main` only calls `hypha::runNode`. Not applicable: a plain node has no `runNode` (guide 10.1). `main` follows
  guide 10.9: one argument (else exit 2), `ConfigContext`, `unreadKeys()`, exit codes 0/70/75/78.
- [ ] The logged snapshot shows the expected topics and period. Not done: Step 7 was not run (no binary), and a plain
  node publishes no `~/introspection` (Finding 4).
- [ ] Step 7 was done on the bus, results recorded. Not done (SDL/SDL_image missing; no link).
- [ ] A `hypha launch` unit and an installed TOML exist. TOML installed by `install(DIRECTORY config/)`. No launch unit written.
- [ ] Every blocker, gap, defect and documentation fault is reported; no blocker is open. **One blocker is open** (Finding 1). Finding 2 is a gap, not a blocker.

## Findings

Numbered in the order below: 1 to 7.

[hypha BLOCKER] Service requests and replies need an identifier in the message; the ROS service types cannot keep their definition
Node:        map_server, `static_map` and `change_map`; ports/map_server/srv/GetMap.srv, srv/LoadMap.srv
ROS 1 use:   `nav_msgs/GetMap` and `nav_msgs/LoadMap` as services: a request, a reply, matched by the call.
hypha today: cpp-api.md section 8: "A request and its answer are two topics: the client publishes the request with an identifier such as a sequence number, and the server publishes the reply with the same identifier." The identifier is a field of the message; no helper matches replies without one. The guide section 4 row for `ros::ServiceServer` uses `Arrivals<Srv::Request>` and `Output<Srv::Response>` matched by an identifier.
Impact:      The port adds `uint32 request_id` to both messages of each service. Generated `map_server_msgs/GetMapResponse` and `map_server_msgs/LoadMapResponse` carry their own `TYPE_NAME` and MD5, so a ROS client, or `hypha_ros_bridge`, cannot call `static_map` or `change_map` under the ROS names. The services exist only as topic pairs for hypha peers. The ROS-side consumers in upstream (`test/consumer.py`, the rostest `call_service` case) cannot be ported as they are.
Evidence:    `.sdk/bin/hypha_msggen --package map_server_msgs --srv-dir ports/map_server/srv ...` writes `LoadMapResponse.h` with `TYPE_NAME = "map_server_msgs/LoadMapResponse"`, MD5 `b5c83d89d5b07bf158086a7d58aa8c61`, and `uint32_t request_id`. The ROS 1 definition has no such field (ros/common_msgs, nav_msgs/srv/LoadMap.srv).
Proposal:    A hypha service helper that matches a reply to its request by an identifier held outside the payload (in the topic or the header), so that the ROS definition is kept and a bridge can map the pair to a ROS service.

[hypha GAP] The SDK ships no service definitions, and a standard package such as nav_msgs cannot be declared again
Node:        map_server, the `map_server_msgs` package (CMakeLists.txt, `hypha_generate_messages` with `SRV_DIR srv`)
ROS 1 use:   `nav_msgs/GetMap` and `nav_msgs/LoadMap` from the `nav_msgs` package.
hypha today: `.sdk/share/hypha/msg/nav_msgs/` holds five `.msg` files (GridCells, MapMetaData, OccupancyGrid, Odometry, Path) and `.sdk/include/nav_msgs/` the same; there is no `.srv` file anywhere in `.sdk/share`. `lib/cmake/hypha/hyphaMessages.cmake` says hypha's standard packages come with the installed hypha.
Impact:      The port cannot name its service types `nav_msgs::GetMap` and `nav_msgs::LoadMap`. It copies the two ROS definitions into a package of its own, `map_server_msgs`, which changes the type names (Finding 1).
Evidence:    `ls .sdk/include/nav_msgs` gives no GetMap.h or LoadMap.h. `find .sdk/share -name '*.srv'` gives nothing. A scratch project calling `hypha_generate_messages(PACKAGE nav_msgs SRV_DIR <port>/srv DEPENDS std_msgs)` configures and then fails at build: `Error: 'nav_msgs' is both the generated package and a dependency`.
Proposal:    Ship the `.srv` definitions of the standard packages in `share/hypha`, the same as the `.msg` ones, so that a port can name `nav_msgs::GetMap` as ROS does.

[hypha DOCS] The migration guide does not say how a plain node serves a request and a reply
Node:        map_server, `static_map` and `change_map` (ports/map_server/include/map_server/map_server_node.h, the two `on*Request` callbacks)
ROS 1 use:   a `ros::ServiceServer` in a node that also publishes from callbacks (not a cycle).
hypha today: ros1-migration-guide.md section 4 maps `ros::ServiceServer` to `Arrivals<Srv::Request>` and `Output<Srv::Response>`, which are cycle ports. Section 10.1 selects a plain node for this node, and section 10 has no service row.
Impact:      I wrote the two callbacks myself, on `node.subscribe` and `node.advertise`, with the request copied and the identifier set by hand. I had to read cpp-api.md section 8 to know that a reply needs an identifier.
Evidence:    Guide section 4 table row "`ros::ServiceServer`"; section 10 headings 10.1 to 10.9 contain no service row.
Proposal:    Add a service row to section 10 for a plain node, with the identifier rule of cpp-api.md section 8.

[hypha DOCS] A plain node publishes no ~/state or ~/introspection, and the guide expects both; cpp-api.md says a custom main publishes them itself but no example does
Node:        map_server, `main` (ports/map_server/src/main.cpp)
ROS 1 use:   the node report (`~/state`, `~/introspection`) that a supervisor or a `hypha topic echo` reads.
hypha today: ros1-migration-guide.md Step 7 items 2 and 4 to 6 read `/<node>/introspection` and `/<node>/state`, which `runNode` publishes. Section 10 says a plain node has no `runNode`, so it has neither. cpp-api.md section 2 says "A program with its own main() gets neither ... it publishes both itself" and names `hypha::introspect()` and `hypha::nodeState()`; section 9.1 says "No example calls them".
Impact:      I did not write the report publishing myself (it would be a second implementation of `runNode`'s report). Step 7 items 2, 4, 5, 6 and section 9 checklist items about the logged snapshot cannot be run for this node.
Evidence:    `grep -rn 'nodeState\|introspect()' ../Hypha/examples` finds no caller; `cpp-api.md` section 9.1 line "No example calls them".
Proposal:    State in guide section 10 what a plain node must publish (the report) and give one example that calls `hypha::introspect()` and `hypha::nodeState()`.

[hypha DOCS] Guide Step 6 says callback tests run through StepHarness; StepHarness runs cycle steps only
Node:        map_server, the callbacks `onGetMapRequest` and `onChangeMapRequest`; ports/map_server/test/rtest_map_server.cpp
ROS 1 use:   a test of a callback, which calls it with a message and reads what it published.
hypha today: ros1-migration-guide.md Step 6: "Tests of a callback or a timer run the step of a node that was not started through `hypha::testing::StepHarness`". cpp-api.md section 5.4 "Test a step without a bus": the harness "runs the step of a cycle that was not started". Section 10 gives no test method for a plain node.
Impact:      A plain node's callback cannot be tested with the harness. I re-expressed the rostest as a test that runs the server node and a client node on the bus in one process (`runFor`), which is a different method from the guide's.
Evidence:    `grep -n 'StepHarness' ../Hypha/docs/cpp-api.md` gives section 5.4 only; the harness class takes a cycle (`harness.step(node, time)` with `CycleTime`).
Proposal:    Say in Step 6 that StepHarness is for cycles, and name the test method for a plain node.

[hypha DOCS] The guide has no row for `ros::Time::waitForValid()`, and no document says whether `hypha::now()` is valid before the first clock sample
Node:        map_server, `MapServer::loadMapFromValues` (ports/map_server/include/map_server/map_server_node.h, around line 185)
ROS 1 use:   `ros::Time::waitForValid()` before `ros::Time::now()`, so that a map is stamped with simulated time (upstream comment "To make sure get a consistent time in simulation").
hypha today: ros1-migration-guide.md section 4 maps `ros::Time::now()` to `hypha::now()`; no row covers `waitForValid()`. `grep -rl waitForValid ../Hypha/docs` finds no page. cpp-api.md section 3 says only that "There is no implicit Time to RosTime conversion" and that `hypha::toRosTime(hypha::now())` throws outside range.
Impact:      I removed the call (glue). Whether the stamp of the map is valid under `HYPHA_USE_SIM_TIME=1` before the first `/clock` sample is not documented, so the one simulation case of this node is open.
Evidence:    `grep -rl 'waitForValid' ../Hypha/docs | wc -l` gives 0.
Proposal:    Add the row to guide section 4, with what `hypha::now()` returns before the first clock sample.

[hypha DOCS] `publish()` is `[[nodiscard]]`, so ported logic lines that ignore the result warn
Node:        map_server, `MapServer::loadMapFromValues` (the `metadata_pub_.publish` and `map_pub_.publish` lines), and the two reply publishes in the request callbacks
ROS 1 use:   `pub.publish(msg);` with no result, in logic that section 5 says to keep.
hypha today: ros1-migration-guide.md section 10.3 says `publish(msg)` "returns `bool` (`[[nodiscard]]`)" in its table, so the attribute is documented there, but section 2.1 and section 5 keep the logic line unchanged and do not say what to do with the result.
Impact:      The compiler reports `-Wunused-result` on 4 lines of the header (139, 165 are the reply publishes of the glue; 195, 196 the logic publishes). Each is reported once per translation unit that includes the header (main.cpp and rtest_map_server.cpp). I did not change the logic lines; the reply publishes in the glue have no check either.
Evidence:    `cmake --build <scratch> --target node_objects` (C++23, -Wall -Wextra -Wpedantic) gives "ignoring return value of function declared with 'nodiscard' attribute" at map_server_node.h lines 139, 165, 195, 196.
Proposal:    Say in section 5 whether a ported publish result is checked (for example with `HYPHA_LOG_ERROR` on false) or ignored with a `(void)` cast.

## Build and check evidence

- `HYPHA_DOMAIN=port_map_server scripts/build.sh map_server` exits 1 at configure:
  `CMake Error at ... FindSDL.cmake:224 ... Could NOT find SDL (missing: SDL_LIBRARY SDL_INCLUDE_DIR)` at `ports/map_server/CMakeLists.txt:19`.
  `find_package(hypha)`, GTest, Bullet, Boost and yaml-cpp were found before it. SDL_image is not installed either
  (`find /opt/homebrew -name SDL_image.h` gives nothing; no `sdl2_image` in Homebrew). Neither was installed (not in scope).
- Scratch compile (outside the port, `scratchpad/verify`): `cmake --build --target node_objects` with the port's
  `srv/` and `main.cpp`, `test/rtest_map_server.cpp`, `test/utest.cpp` as sources, against the installed SDK: exit 0,
  warnings, all in the header: unused variables `origin negate occ_th free_th mode` and parameter `req` (upstream logic, kept),
  and the four nodiscard lines of Finding 7. No link.
- `.sdk/bin/hypha param validate ports/map_server/config/map_server.toml` prints `valid`; the same for `test/map_server_test.toml`.
- `grep -rnE '#include <ros/|ros::|catkin' ports/map_server ...` prints nothing.
- ctest: not run (configure fails before it).
- Not checked: the loader (`image_loader.cpp`) compiles only with SDL; the rtest and the utest have not been linked or run.
- Not done: `scripts/measure.sh --write` (not run, as required); no other port touched.

## Not ported (out of scope, as asked)

- `src/map_saver.cpp` and `scripts/crop_map`: out of scope.
- `test/consumer.py` (rostest consumer of `static_map`, Python): out of scope. It would need Finding 1 resolved.
- `test/rtest.xml` (rostest launch): replaced by the hypha test `map_server_rtest`.

## METRICS (ports/map_server/METRICS)

Computed with `wc -l` and `diff` (not run through `measure.sh`):

- `upstream_lines=568`: `main.cpp` 326 + `image_loader.cpp` 165 + `image_loader.h` 77.
- `glue_removed=66`: lines deleted by `diff` of upstream `main.cpp` against `map_server_node.h` + `main.cpp`
  (the `ros::Time` lines count here too, as changed lines).
- `glue_added=321`: 165 lines added by the same diff, plus `CMakeLists.txt` 89, `config/map_server.toml` 38
  and `srv/*.srv` 29 lines.
- `logic_changed=0`: the only logic-line edits are the section 5 ones (`ros::Time::now()` to `hypha::now()`, two lines,
  and the type-name tokens).
- `agent_model=haiku`. No `agent_turns` written: the count is not known to me.
