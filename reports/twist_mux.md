# twist_mux: port report

Status: NOT FINISHED. One blocker is open (Finding 1): with the upstream values the port forwards
nothing while a higher-priority input has never sent, and it never releases a stalled input. The
port must not be deployed until Finding 1 is closed. Everything else builds and runs as described.

## Decisions

- **Target: `hypha::ApplicationNode`.** Rule: guide section 10.1, row "Its callbacks publish on
  more than one input". The node has no timer that does its work, and its work runs on each sample
  of several inputs, so no single triggered `CycleNode` fits (Step 2 allows one trigger).
  Cost of the choice (guide 10.1): an ApplicationNode judges no input's freshness; see Finding 1.
- `topics` (upstream YAML list of `name`, `topic`, `timeout`, `priority`): `[[topics]]` with `name`
  and `priority`, read with `hypha::config().list("topics")` in the constructor; `topic` is
  `[ports.inputs.<name>]`; `timeout` is not ported (Finding 1). Priority clamped to [0, 255] as
  upstream does (`std::clamp`, the logic of `TopicHandle_`).
- `locks` (same shape): `[[locks]]` with `name` and `priority`; `[ports.inputs.<name>]` with the
  topic. `timeout` not ported (Finding 1). The lock named `joystick` upstream is `joystick_lock` in
  `config/twist_mux.toml` (Finding 3).
- Each `topics` entry: one `subscribe<geometry_msgs/Twist>` with a `VelocityCallback` (one functor
  per input, Finding 9). Upstream queue size 1 is not ported (Finding 6). Callback: `onVelocity`,
  which forwards the twist when `hasPriority` selects it (upstream `VelocityTopicHandle::callback`).
- Each `locks` entry: one `subscribe<std_msgs/Bool>` with a `LockCallback`; stores `locked = data`
  (upstream `LockTopicHandle::callback`, its stamp not ported: Finding 1).
- Publisher `cmd_vel_out`: `advertise<geometry_msgs/Twist>("cmd_vel_out")`, `[ports.outputs.cmd_vel_out]`;
  `publish` checked and logged (Finding 10).
- Selection (upstream `TwistMux::getLockPriority`, `TwistMux::hasPriority`): kept as plain functions
  over plain data in `inc/twist_mux/selection.h`, expressions and order unchanged. The masking term
  `hasExpired()` is not ported (Finding 1).
- `diagnostics_timer_` (1 Hz `ros::Timer`) and `twist_mux_diagnostics*`: not ported (Finding 5).
- Dead upstream code removed: `hasIncreasedAbsVelocity` (never called), the velocity handle's
  `msg_` store (never read), the `window_size` constructor argument (never used), the `@todo` type
  aliases of `TwistMux`.
- Config errors: upstream catches the XML-RPC error, logs `ROS_FATAL` and runs with the entries read
  so far. The port refuses the start (exit 78) for a missing or malformed list, per guide 2.3.
- `main`: `runNode<twist_mux::TwistMux>(argc, argv, "twist_mux")`; `[node].name = "twist_mux"`.
- Licence headers of the derived files kept verbatim (`twist_mux.h`, `twist_mux.cpp`,
  `twist_mux_node.cpp`, `selection.h`); the test carries the notice of `system_blackbox.py`.
- Logic lines changed (METRICS `logic_changed=7`): the timeout logic only: the initial `stamp_(0.0)`
  (upstream `topic_handle.h:65`), `hasExpired()` (`:88-89`), its use in `isMasked` (`:158`) and
  `isLocked` (`:197`), and the two `stamp_ = ros::Time::now();` (`:163`, `:202`). Nothing else.

## Upstream to hypha map

| Upstream | Port |
|---|---|
| `TwistMux` ctor: `topics`, `locks` (xmlrpc) | `TwistMux()`: `list("topics")`, `list("locks")` |
| `VelocityTopicHandle` subscribe (queue 1) | `subscribe<Twist>(name, VelocityCallback)` |
| `LockTopicHandle` subscribe (queue 1) | `subscribe<Bool>(name, LockCallback)` |
| `cmd_pub_` `cmd_vel_out` | `cmd_pub_` `advertise<Twist>("cmd_vel_out")` |
| `diagnostics_timer_`, `updateDiagnostics` | not ported (Finding 5) |
| `getLockPriority`, `hasPriority` | `lockPriority`, `hasPriority` (selection.h) |
| `isMasked`, `hasExpired`, `stamp_` | not ported (Finding 1) |
| `main` (`ros::init`, `spin`) | `runNode` |

## Guide section 9 checklist

- [ ] **Logic files have no diff, except section 5.** Open. Seven physical lines of the timeout logic
  are not ported (Decisions, `logic_changed=7`). Evidence: `grep -n 'hasExpired\|stamp_' ports/twist_mux`
  is empty.
- [ ] **No file reformatted, no comment removed.** Open in part. Upstream comments of the selection,
  the callbacks and the test cases are kept. Removed with their code: the handle-class docs, the
  `@todo` notes of `twist_mux.h`, and the comments of the diagnostics files (not ported). New files
  were not run through a formatter.
- [ ] **Every test that existed before exists and passes.** Open. Upstream cases (`test/system_blackbox.py`):
  `test_empty` passes (`TwistMuxTest.NothingIsPublishedWithoutInput`); `test_basic` and
  `test_basic_with_priorities` are kept as `DISABLED_` cases and fail when run (Finding 1). The
  `fall back` check of `test_basic_with_priorities` is `DISABLED_FallsBackWhenTheHigherInputStops`.
- [ ] **Step tests for usable, stale and never-arrived, positive and negative.** Open in part.
  Usable and negative: `TwistMuxSingleTest.ForwardsItsOnlyInput` (positive),
  `TwistMuxSingleTest.LockStopsTheInputWhileItIsSet` (lock set masks, released forwards) pass.
  Never-arrived: `NothingIsPublishedWithoutInput` passes, but the masking of a never-arrived higher
  input is `DISABLED_BasicForwardsTheInput` (fails). Stale: not possible (Finding 1).
- [x] **No ROS header, `ros::` name or catkin call remains.** Evidence:
  `grep -rnE '#include <ros/|ros::|catkin' ports/twist_mux --include='*.h' --include='*.cpp' --include='*.hpp' --include='CMakeLists.txt'`
  prints nothing (exit 1).
- [x] **Every topic comes from a ports table; required topics have no code fallback.** The node's
  source has no topic string; the test's literal topics are the test client's own (`hypha::Topic`).
- [ ] **Every tuning value from the TOML file, checked for range.** Open in part. Values come from the
  TOML. The range is a clamp (upstream behaviour), not `hypha::constraints`; a refusal would change
  the logic.
- [ ] **Every input port has a `silence_ms` from the input rate.** Open. Not possible for a callback
  subscription: the table rejects the key (Finding 1, evidence below).
- [x] **No input has an age limit besides `silence_ms`.** No age limit in the port. The upstream ones
  are removed, not moved (Finding 1).
- [ ] **The response to each missing or stale input is explicit and approved.** Open. There are no
  verdicts. Current behaviour: an input that has never sent is not masked (Finding 1); a silent input
  produces no output. Nothing is approved.
- [x] **`main` only calls `hypha::runNode`.** `src/twist_mux_node.cpp` is one call. A second argument
  stops the node with 2 (checked below).
- [ ] **The logged snapshot shows the expected topics and period.** Open in part. `~/introspection`
  shows the `topics[i]` and `locks[i]` rows with the configured names and priorities (checked). The
  endpoint rows were not read in full, and the node has no period (no cycle).
- [ ] **Step 7 was done on the bus, and its results are recorded.** Open in part. See "Bus run".
- [ ] **A `hypha launch` unit and an installed TOML file exist.** Open in part. The unit
  `config/twist_mux.units.toml` exists and ran once from a scratch copy with the build paths
  (`hylaunch up`, then `hylaunch down`). The TOML is not installed: `cmake --install` was not run.
- [ ] **Every blocker, gap, defect and documentation fault is reported. No blocker is open.** Open:
  Finding 1 is a blocker.

## Bus run (guide Step 7)

Environment: `HYPHA_DOMAIN=port_twist_mux`; node `build/twist_mux/twist_mux ports/twist_mux/config/twist_mux.toml`.

1. Start and manifest: `hypha param validate` on the TOML: `valid`, exit 0. The node starts and
   publishes `~/introspection` (configuration rows `topics[0..3]` and `locks[0..1]` read; the rest of the output was cut).
2. Input waiting: `hypha topic echo /twist_mux/state` with no publisher: `state: 0` (INPUTS_USABLE),
   `inputs:` empty. Guide Step 7 item 4 expects WAITING. Recorded as Finding 2.
4. Inputs on the bus (`probe_pub`, a scratch publisher at 20 Hz, and `hypha topic echo /twist_mux/cmd_vel`):
   - A: `/nav_vel` (navigation, priority 10), 3 s = 60 messages: 0 forwarded.
   - B: `/joy_vel` (joystick, priority 100), 2 s = 40 messages: 40 forwarded, all `linear.x: 0.9`.
   - C: `/nav_vel`, 2 s = 40 messages, joystick silent since B: 0 forwarded.
   Upstream expectation in C: navigation forwarded after joystick's 0.5 s timeout. Observed: none
   (Finding 1).
5. Stop an input: `~/state` does not change (no verdict; Finding 1, Finding 2).
9. Stop: `kill` (SIGTERM) of the process; not Ctrl-C. The process ended. `hypha clean` run after it.
- Start-up refusals (scratch copies of the TOML, each run as `twist_mux <file>`):
  - no `[ports.inputs.navigation]` table: exit 78, `node failed in setup: hypha: ports.inputs.navigation failed: NotAvailable`.
  - `priority = "10"`: exit 78, `parameter 'topics[0].priority' is set, but its value has another type`.
  - `timeout = 0.5` in `[[topics]]`: exit 78, `unread parameter(s): topics[0].timeout`.
  - `silence_ms = 500` in `[ports.inputs.navigation]`: exit 78, `unread parameter(s): ports.inputs.navigation.silence_ms`.
  - a velocity and a lock both named `joystick`: exit 78, TOML `duplicate key` (Finding 3).
  - a second argument: exit 2, `usage: twist_mux [parameter_file]`.
- Launch unit: `hylaunch up` on a copy of `config/twist_mux.units.toml` (paths changed to the build),
  session up with 1 unit; the node ran in its window; `hylaunch down --session ... <file>`: down, exit 0.
- Not run: `hypha topic list` (item 3), the ROS comparison (item 7).

## Tests

`scripts/build.sh twist_mux` (exit 0) ends with:

```text
1/1 Test #1: twist_mux_test ...................   Passed    4.95 sec
100% tests passed, 0 tests failed out of 1
Total Test time (real) =   4.95 sec
```

gtest: `PASSED 3` (`NothingIsPublishedWithoutInput`, `ForwardsItsOnlyInput`, `LockStopsTheInputWhileItIsSet`),
`DISABLED 4` (`DISABLED_BasicForwardsTheInput`, `DISABLED_BasicWithPriorities`,
`DISABLED_FallsBackWhenTheHigherInputStops`, `DISABLED_LockMasksOnlyTheLowerPriorities`).
Run with `--gtest_also_run_disabled_tests`, all four fail with `Actual: false` at the forwarding
check (expected: a command). Their values are the upstream values (`system_config.yaml`: input1 5,
input3 10, emergency_10 lock 10); their timeouts are absent (Finding 1).

## Findings

Each in the form of guide section 8. Each title's tag gives the class.

```text
[hypha BLOCKER] An ApplicationNode input has no age verdict, so the upstream timeouts and the never-arrived mask cannot be ported
Node:        src/twist_mux.cpp:101-102 (onVelocity), :109-111 (onLock); inc/twist_mux/selection.h:25.
             Upstream include/twist_mux/topic_handle.h:65, :88-89, :158, :163, :197, :202.
ROS 1 use:   each input has a timeout in seconds. An input older than its timeout is masked (velocity)
             or locked (lock). A velocity whose timeout is positive and that never sent is masked
             (its stamp is 0). Upstream test/system_config.yaml: 0.7, 0.0, 0.3 (velocities), 0.5, 0.0 (locks).
hypha today: verdicts (usable, stale, NeverArrived) and silence_ms exist for cycle inputs only
             (cpp-api.md 5.1, 5.3; guide 10.1 "An ApplicationNode has none of the first column").
             A callback subscriber "never discards a frame for its age" (cpp-api.md 5.1).
Impact:      the port cannot release a stalled input nor mask a never-arrived one. With the upstream
             priorities, a higher input that never sent blocks every lower one: navigation is never
             forwarded while joystick (100) has never sent. The port keeps the priority and lock logic
             and drops the expiry (logic_changed=7). It must not be deployed.
Evidence:    bus run, A/B/C above: 100 navigation messages sent, 0 forwarded; 40 joystick messages,
             40 forwarded. Expected (upstream) in C: navigation forwarded after the 0.5 s timeout.
             gtest: build/twist_mux/twist_mux_test --gtest_also_run_disabled_tests
             --gtest_filter='*DISABLED*': 4 failures, all `Actual: false`.
             Start-up: `silence_ms = 500` under `[ports.inputs.navigation]` exits 78,
             `unread parameter(s): ports.inputs.navigation.silence_ms`; `timeout` under `[[topics]]`
             exits 78, `unread parameter(s): topics[0].timeout`.
Proposal:    a verdict for a callback input (NeverArrived, Stale) judged on silence_ms, sent-time based
             as for cycle inputs. Or a rate cycle with one Arrivals port per input that processes the
             step's samples in stamp order (hypha::visitArrivalsInOrder, cycle_arrivals_merge.h) with
             the same verdicts. The second is not tested; guide 10.1 does not list it.
```

```text
[hypha DOCS] Guide Step 2 says to replace an own staleness check with silence_ms, and section 10 gives no port for it
Node:        src/twist_mux.cpp:101-102, the blocked expiry.
ROS 1 use:   a per-input age that decides which input wins.
hypha today: Step 2 table: "Own staleness check ... Replace it with the port's silence_ms". Section 10.1:
             "An ApplicationNode has none of the first column: freshness is judged for cycle inputs only."
Impact:      section 10.1 sends a node whose callbacks publish on several inputs to an ApplicationNode,
             and then no step of the guide gives an age for those inputs. The migration stops at Finding 1.
Evidence:    the two passages quoted; the rejected `silence_ms` (Finding 1).
Proposal:    a row in 10.1 for "an age decides between several inputs", naming what to use.
```

```text
[hypha GAP] ~/state is INPUTS_USABLE with an empty inputs list while no input has a publisher
Node:        the node report of ports/twist_mux (runNode, ~/state); inputs at src/twist_mux.cpp:76-92.
ROS 1 use:   none in the ROS node; the operator needs to see that the mux waits for its inputs.
hypha today: hypha_msgs/NodeState.msg: INPUTS_USABLE=0, WAITING=1, DEGRADED=2. cpp-api.md 5.1 and guide 10.1:
             freshness is judged for cycle inputs only; guide Step 7 item 4 expects WAITING with no input publisher.
Impact:      the mux reports INPUTS_USABLE with five unconnected inputs. Step 7 item 4 cannot be observed.
Evidence:    `hypha topic echo /twist_mux/state` with no publisher: `state: 0`, `inputs:` empty; the node log
             shows `no publisher connected to topic '/nav_vel' ... after 5000 ms` for each input.
Proposal:    judge subscription inputs in ~/state, or list them in `inputs` with a connected-publisher count.
```

```text
[hypha GAP] A velocity input and a lock cannot share a name, so the upstream default configuration cannot be copied as is
Node:        config/twist_mux.toml (lock `joystick_lock`, port `[ports.inputs.joystick_lock]`).
ROS 1 use:   topics and locks are two lists with two name spaces; the upstream defaults name one velocity
             and one lock `joystick` (topic /joy_vel, lock /joy_priority).
hypha today: one `[ports.inputs]` table space per node (guide 2.2). The second table is a TOML error.
Impact:      the deployment renames the lock. The name is only an identifier in this node; it decides
             nothing (diagnostics, the only other user, is not ported).
Evidence:    scratch TOML with `[ports.inputs.joystick]` twice: exit 78, `TOML parse error ... duplicate key`.
Proposal:    a port key inside each list entry (for example `[[locks]] port = "..."`), or a second table
             space for the lists of one node.
```

```text
[hypha DOCS] A second Node with another parameter file, or none, is refused, and the cited section does not say so
Node:        ports/twist_mux/test/twist_mux_test.cpp SetUp (second Node). Same pattern in
             ports/map_server/test/rtest_map_server.cpp (`hypha::Node("map_client_test")`): not run.
ROS 1 use:   a client in the same process as the node under test.
hypha today: docs engineering-traps.md (the `[log]` paragraph): "A second Node with another parameter file
             also throws std::runtime_error with status InvalidState (cpp-api §2)." cpp-api.md §2 does not
             state it. node.h:174-175: "A second Node joins the session and keeps the first name."
Impact:      a file-less client next to a configured node is refused at construction. The port's test gives
             the client the same file.
Evidence:    reproduced after `hypha clean` (domain stopped): `hypha::Node server("twist_mux", cfg);
             hypha::Node client("twist_mux_test");` throws `creation failed: InvalidState`; the same with
             `hypha::Node client("twist_mux_test", cfg)` works.
Proposal:    state the rule in cpp-api.md §2 and node.h, with the file-less case.
```

```text
[hypha GAP] No diagnostics publisher: the upstream /diagnostics status (diagnostic_updater, 1 Hz) is not ported
Node:        inc/twist_mux/twist_mux.h:46 (comment); upstream src/twist_mux_diagnostics.cpp and the timer of
             src/twist_mux.cpp (diagnostics_timer_, updateDiagnostics).
ROS 1 use:   a diagnostic_updater Updater on a 1 s timer publishes diagnostic_msgs/DiagnosticArray on
             /diagnostics: a summary (loop time, data age), one row per input (masked or not, locked or free)
             and the current priority.
hypha today: the message types are in the SDK (`include/diagnostic_msgs/`); there is no updater or publisher
             helper for them. `~/state` carries hypha_msgs/NodeState only. The `diagnostic` tag of cpp-api.md 5.3
             is an output drop policy, not a diagnostics feature.
Impact:      the status is not published. A hand-made publisher is a shim (guide 8), so it is not written.
Evidence:    `grep -rli 'diagnostic_updater\|DiagnosticArray' .sdk/include` finds only the generated message headers.
Proposal:    a diagnostics report of the node (per endpoint and input rows) on a hypha topic, or a helper that
             publishes diagnostic_msgs/DiagnosticArray from the node report.
```

```text
[hypha GAP] Upstream queue size 1 has no hypha counterpart: the callback subscriptions keep 32 samples
Node:        src/twist_mux.cpp:76-92 (setup); upstream include/twist_mux/topic_handle.h:153 and :188 (queue 1).
ROS 1 use:   nh.subscribe(topic, 1, ...): only the newest unprocessed velocity is kept, older ones are dropped.
hypha today: guide 4, "Queue sizing": no queue_size. A callback subscriber queues the policy's maxDepth,
             32 for the default policy. cpp-api.md 5 and 7: a hypha::Qos option sets it per subscription.
Impact:      after a stall, up to 32 queued velocities are forwarded in order, where ROS forwarded one.
             The port keeps the default. Not measured.
Evidence:    from the docs only (not run).
Proposal:    say in the guide how queue size 1 maps (a Qos with maxDepth 1 on the subscription, and what
             happens to the older samples), and what a Qos on one endpoint does to the others of the topic.
```

```text
[hypha DOCS] No recipe for N subscriptions named from a parameter list in an ApplicationNode
Node:        src/twist_mux.cpp:76-92 (one subscription per list entry).
ROS 1 use:   read a list of topic entries from the parameter server and subscribe to each one in a loop.
hypha today: guide 10.3 names each subscription in the code, one by one; cpp-api.md 9 and examples/sensor_fusion show a list of names
             for a composed Cycle only (`inputs.emplace_back(cycle, parameter)`). node.h:223 takes a run-time
             port name.
Impact:      found by reading the header; it works (five ports from the list in the bus run).
Evidence:    bus run; the tests.
Proposal:    a short section 10 example with a list of names and one subscription each.
```

```text
[hypha GAP] ugly: one named functor per input, because hypha::bind passes the message only
Node:        src/twist_mux.cpp:36-57 (VelocityCallback, LockCallback).
ROS 1 use:   nh.subscribe(topic, 1, &VelocityTopicHandle::callback, this): each input is its own object.
hypha today: hypha::bind<&Cls::fn>(obj) (hypha/callback.h) passes the message; no input index. AGENTS.md 5
             asks for named functors rather than stored lambdas.
Impact:      two small functor structs; the index is carried into the member function.
Evidence:    callback.h, MemberCallback.
Proposal:    hypha::bind<&Cls::fn>(obj, index) with bound arguments.
```

```text
[hypha GAP] ugly: publish() is [[nodiscard]], so every output send carries a status check and a log
Node:        src/twist_mux.cpp:114-121 (publishTwist).
ROS 1 use:   pub.publish(msg); with no result.
hypha today: publisher.h:37 `[[nodiscard]] bool publish(...)`; guide 5 row requires the check and the log.
Impact:      five lines on the forwarding path. Unchecked, the compiler warns.
Evidence:    scratch publisher without the check: `warning: ignoring return value of function declared with
             'nodiscard' attribute`.
Proposal:    none; the rule is sound. Recorded because it is forced.
```

## Not finished

- Finding 1 (BLOCKER) is open. The node forwards nothing while a higher-priority input has never sent, and
  never releases a stalled input. The three upstream cases that depend on it are `DISABLED_`.
- Diagnostics (Finding 5): not ported.
- Queue size (Finding 6): not mapped; the default depth is in use.
- Step 7 item 3 (`hypha topic list`) and item 7 (the ROS comparison) were not run. Item 9 was a SIGTERM.
- The unit in `config/` is not installed (`cmake --install` not run).
- `build/twist_mux_tests_block.txt` was already in `build/` before this run and is not part of the port.
  I read its first 300 bytes by mistake and did not use it.
