# twist_mux: port report

Status: FINISHED WITH OPEN ITEMS. The port builds, its 18 test cases pass (15 step tests, 3 bus tests),
it runs on the bus, and its negative start checks behave as the guide asks. No BLOCKER is open. Open
items: the checklist boxes below marked OPEN, the untimed-lock health problem (finding 1), and the
ROS comparison (Step 7 item 7), which was not run.

Environment facts that bear on this report:

- `HYPHA_COMMIT` names `e92bcf7`. The docs and examples were read from
  `/Users/vitpe/git/Hypha/.claude/worktrees/playground-integration` (the tree the SDK in `.sdk/` was built
  from, as the brief says). API names were checked against `.sdk/include`; the headers were read where the
  docs did not say (findings 2, 5, 6).
- Upstream: `noetic-devel`, commit `2ba6c30` (see `ports/twist_mux/UPSTREAM.md`).
- Tests and the bus run used `HYPHA_DOMAIN=port_twist_mux`. Each `hypha_add_test` run has its own domain.
- A scratch publisher (`topic_probe`, built in the session scratchpad, not in the port) drove the bus
  for Step 7 and the Performance section, because `hypha` has no publish command.

## Decisions

- **Target: `hypha::CycleNode`, a triggered cycle.** Rule: guide section 3 Step 2 (the node has no timer;
  its work runs in the callbacks of several subscriptions, so one triggered cycle has one trigger per
  velocity input) and section 10.1 ("runs on each sample of one or several inputs"). Not an
  `ApplicationNode`: no worker thread, no shim of a ROS client library, no callback that publishes outside
  a step. This is the shape of `crates/hypha-cxx/test/test_twist_mux_shape.cpp`, with the logic kept.
- **Upstream subscriber, each `topics` entry (`VelocityTopicHandle`, queue 1)** becomes
  `VelocityInput::port`, an `Arrivals<Twist>` made a trigger with `setTrigger` in the constructor, tagged
  `advisory`: it is idle in normal use (guide's own example of a joystick), so its silence does not degrade
  `~/state`. Its `timeout` is `silence_ms`. The queue of 1 has no counterpart: it is the newest-sample
  subscriber of issue #210, and the default `perStep` applies.
- **Upstream subscriber, each `locks` entry (`LockTopicHandle`, queue 1)** becomes `LockInput::port`, a
  `Latest<Bool>` (the callback only stored the value: guide Step 2). Its `timeout` is `silence_ms`. A lock
  with timeout 0.0 has no `silence_ms` and is made `unsupervised` (`hypha::unsupervised(!expires)`, from
  whether `silence_ms` is set). See findings 1, 2.
- **Upstream publisher `cmd_pub_` (`cmd_vel_out`, queue 1)** becomes `Output<Twist> cmd_vel_out`. The queue of
  1 has no counterpart (guide section 4, queue sizing). The step sends at most one message (perStep 1).
- **Upstream timer `diagnostics_timer_` (1 Hz, `updateDiagnostics`)** is removed: its only work was the
  `/diagnostics` status, which is not ported (issue #217). One comment in `inc/twist_mux/twist_mux.h` names
  the issue. `twist_mux_diagnostics.{h,cpp}` and `twist_mux_diagnostics_status.h` are not taken.
- **Upstream parameter `topics` (list)** and **`locks` (list)** become one table each,
  `[ports.inputs.<name>]` with `topic`, `silence_ms` (not for an untimed lock) and `priority`. The names
  are given to the constructor from `main` (finding 4).
- **Upstream `timeout` per entry**: seconds become `silence_ms` in milliseconds. 0.5 gives 500, 0.7 gives
  700, 0.3 gives 300. A lock with 0.0 has no key (unsupervised, finding 1). A velocity with 0.0 gets
  `silence_ms = 3600000`, the largest limit a trigger may have: a deviation, finding 3.
- **Upstream `priority` per entry** is read in each input's constructor with
  `hypha::config("ports.inputs.<name>").required<int64_t>("priority", hypha::constraints::range(0, 255))`
  (guide section 2.2, the ported key of an input table). Upstream clamped it with `clamp(priority, 0, 255)`;
  here an out-of-range value stops the node with exit 78 (guide section 9, range check). **Behaviour change
  for the user to confirm.**
- **Upstream `name` per entry** is the port name and the table name. The velocity name is kept in
  `VelocityInput::name` for the `hasPriority` comparison, as upstream compared names.
- **Upstream `TwistMux(int window_size = 10)`**: the argument was unused and is removed.
- **Upstream XML-RPC parameter parsing (`xmlrpc_helpers.h`, `getTopicHandles`)** is replaced by the
  configuration. Upstream caught a parse error, logged `ROS_FATAL_STREAM` and kept the handles it had made.
  Here a refused table stops the node (exit 78; guide section 2.3, fail restrictive). **Behaviour change;
  the ROS node had a rule (keep going with fewer inputs), so the guide says ask the user.** Open.
- **Upstream `hasIncreasedAbsVelocity`** (`src/twist_mux.cpp`) has no caller in the package (`grep`
  finds only its definition). It is removed as dead code. This is the only logic line removed outright; it
  is counted in `logic_changed`.
- **Upstream `ROS_INFO_STREAM` in the subscriber handle's constructor** (topic, timeout, priority per input)
  is removed: the manifest on `~/introspection` lists each input with its topic, `silence_ms` and
  `priority` (checked on the bus). `ROS_DEBUG_STREAM("Priority = ...")` became `HYPHA_LOG_DEBUG`.
- **Upstream expiry (`hasExpired`) and lock rule (`isLocked`)** are kept as `VelocityInput::isMasked` and
  `LockInput::isLocked`, with their comments. `hasExpired()` is `!port.usable()` (guide section 2.1:
  supervision is replaced by `silence_ms` and `usable()`). For a lock: `(expires && !usable) || (usable && data)`.
- **Upstream callback and `hasPriority`/`getLockPriority`** keep their expressions and order, and their
  comments. The callback is `velocityCallback`, called by `step` for the input whose `samples()` is not empty.
- **The ports are reached through `velocity(name)` and `lock(name)`**, public accessors that the step tests
  use to drive each port (the ports themselves are members of the input structs, which are public).
- **Tests.** The three upstream cases (`test_empty`, `test_basic`, `test_basic_with_priorities`) are bus
  tests in `test/test_twist_mux_bus.cpp`, with the publishers of `rate_publishers.py` (`Repeated`) and the
  20 Hz `emergency_255` publisher of `system.test`. The values are those of `system_config.yaml`
  (`test/twist_mux_test.toml`). `system_blackbox.py` has no further cases (its own TODO). Step tests in
  `test/test_twist_mux_step.cpp` cover each verdict of each input.
- **Logging**: `ROS_*` became `HYPHA_LOG_*`. Upstream comments on removed glue went with it (listed under
  checklist item 2).
- **Configuration files**: the production values are `config/twist_mux.toml` (the YAML of `config/` and the
  remaps of `launch/twist_mux.launch`). The joystick lock is named `joystick_lock`, as the guide's rule for a
  velocity and a lock with the same name says. `config/twist_mux.units.toml` is the launch unit.
- **Multiple triggers work as documented.** Three velocity triggers in one node, each with its own
  `silence_ms`, step once per sample (`docs/cpp-api.md` "Triggered cycles"). This is the case of triage
  issue #206 ("publishes on any of N inputs"), and the bus run shows it.

## Checklist (guide section 9)

- [OPEN] **Logic files have no diff, except the edits of section 5.** Logic changed beyond section 5: the
  dead function removed (14 lines, `logic_changed=14` in METRICS); the expiry rules rewritten as
  `usable()` (supervision, section 2.1); the lock predicate for an untimed lock (finding 2). Accessor
  renames (`getPriority()` to `priority`, `getName()` to `name`) follow the removal of the handle classes.
  The brief's exception covers the removed glue classes.
- [x] **No file reformatted; no comment removed.** Comments kept: the `TwistMux` class comment, the
  `hasPriority` comment, the `getLockPriority` comment, the callback's priority comment, and the `hasPriority`
  rule text. Comments that went with removed glue: `topic_handle.h` (the `TopicHandle_` documentation, the
  `hasExpired` note "If the timeout is set to 0.0, this function always returns false" (its fact now sits in
  `LockInput`, see finding 3 for velocities), the `getName` and `getTopic` accessors), `twist_mux.h`
  (forwarding declarations, the two `@todo` lines on containers, the note on the handle vector, the
  diagnostics fields), `utils.h` (the `clamp` note), `xmlrpc_helpers.h` (the `XXX` note), the diagnostics
  headers (issue #217). The YAML comments are rewritten as TOML comments, and the lock note "must be of type
  std_msgs::Bool?!!!" is answered by the `std_msgs::Bool` port type.
- [x] **Every test that existed before exists and passes.** `test_empty`, `test_basic`,
  `test_basic_with_priorities` are `TwistMuxBus.NothingIsPublishedWithoutAnInput`,
  `ABasicInputIsPublishedAsItIs`, `AHigherInputTakesOverAndFallsBack`. `ctest`: 3 of 3 pass (3 runs).
- [x] **The step has tests for usable, stale and never-arrived inputs, positive and negative.** In
  `test_twist_mux_step.cpp` (15 tests, all pass): input1 usable (`AUsableInputIsForwardedAsItIs`), stale
  (`AStaleSampleOfAnInputIsNotForwarded`), never arrived (`NothingIsSentWithoutAnInput`); input2 usable
  (`AnHourLimitInputIsUsableAfterTenMinutes`), stale (`AnHourLimitInputIsStaleAfterAnHour`), never arrived
  (the setup); input3 usable and expired (`AUsableHigherInputSuppressesALowerOneUntilItExpires`), never
  arrived (`ANeverArrivedHigherInputMasksNothing`); emergency_255 engaged (`AHighLockMasksEveryVelocity`),
  stale (`AStaleExpiringLockCountsAsLocked`), never arrived (`ANeverArrivedExpiringLockCountsAsLocked`);
  emergency_10 holds a value (`AnUntimedLockHoldsItsValue`), never arrived (`AnUntimedLockIsFreeUntilItsFirstMessage`).
  Plus the tie (`ATieAtOneInstantForwardsOnlyTheHigher`), the priority rule (`ALockMasksOnlyTheLowerPriorities`)
  and the fallback step (`AFallbackStepSendsNothing`).
- [x] **No ROS header, `ros::` name or catkin call remains.** The grep below is empty.
- [x] **Every topic comes from `[ports.inputs.<name>]` or `[ports.outputs.<name>]`.** The names are in code
  (finding 4). The topics are in the TOML and no topic name is in code.
- [x] **Every tuning value comes from the TOML file, checked for range.** Priority: `range(0, 255)`, checked:
  priority 300 gives exit 78 with `must be in [0, 255]`. `silence_ms`: the framework's limit of 1 ms to 3600 s.
- [OPEN] **Every input port has a `silence_ms`.** Velocity inputs and the two timed locks have one. The
  three untimed locks (`pause`, `loop_closure`, `joystick_lock`) and the test's `emergency_10` have none by
  design (ROS timeout 0.0); finding 1 and finding 7.
- [x] **No input has an age limit besides `silence_ms`.** No clock is read in the node: `grep` finds no
  `now`, `Time` or `steady` in `src/` or `inc/` (`CycleTime` is only the step's signature).
- [OPEN] **The response to each missing or stale input is explicit and approved.** The response is the
  upstream one: a masked input publishes nothing, and a stale or never-arrived lock masks as ROS does. It is
  not approved by the user. Ask the user to approve it. Also open: the parse-error change (decisions).
- [x] **`main` only calls `hypha::runNode`.** Yes. One argument at most; a second argument exits 2 (checked).
- [x] **The logged snapshot shows the expected topics and period.** `hypha topic echo
  /twist_mux/introspection` lists every input's topic, `silence_ms` and `priority`, as in the TOML; the
  output rate matches the input rate (Performance).
- [x] **Step 7 was done on the bus, and its results are recorded** (section "Step 7 on the bus"). Item 7
  (the ROS comparison) is not done.
- [x] **A `hypha launch` unit and an installed TOML file exist.** `config/twist_mux.units.toml` and
  `config/twist_mux.toml`, installed by `install(DIRECTORY config/ ...)`. The unit was not run through
  `hypha launch`.
- [x] **Every blocker, gap, defect and documentation fault found is reported.** Findings 1 to 10 below.
  No finding is classed BLOCKER: the node runs and does what the upstream rules say for every case tested,
  with the deviations and the health problem reported.

## Step 7 on the bus

All runs used `HYPHA_DOMAIN=port_twist_mux`, the production TOML, and a fresh `hypha clean` before each start.

1. Start: `build/twist_mux/twist_mux ports/twist_mux/config/twist_mux.toml`, `hypha topic list` shows
   `/twist_mux/introspection` and `/twist_mux/state`.
2. `hypha topic echo /twist_mux/introspection`: the configuration rows are the TOML values
   (`ports.inputs.navigation.priority = 10`, `ports.inputs.navigation.silence_ms = 500`, topics `/nav_vel` ...,
   output `/twist_mux/cmd_vel`).
3. `hypha topic list` as above.
4. No inputs at all: `~/state` shows `state: 1` (WAITING) with the three untimed locks at verdict 1
   (NeverArrived). With the three locks published (false, 2 Hz for 2 s), `state: 0` (INPUTS_USABLE). See
   finding 1.
5. Navigation at 10 Hz with the locks live: `hypha topic hz /twist_mux/cmd_vel` 10.03 Hz (window 10).
6. Stop an input: `/nav_vel` silent, its output stops after its 500 ms. A timed lock (`pause` with a scratch
   copy that has `silence_ms = 500`) silent: `~/state` goes from `0` to `2` (DEGRADED), and navigation stops
   in the same window.
7. Not run: the ROS comparison (`scripts/compare-ros.sh` needs Docker and the ROS image; not available here).
8. Negative start checks: a missing `[ports.inputs.tablet]` table, `priority = "10"` (a text value), the test
   TOML under the production binary, and a missing file give exit 78 each, with a message. A second argument
   gives exit 2 (`usage: twist_mux [parameter_file]`).
9. `SIGINT` / Ctrl-C: not run. The node was stopped with `pkill` in every run.

Priority and lock behaviour on the bus (`/nav_vel` at 10 Hz throughout, `/joy_vel` at 10 Hz from 2 s to 4 s,
`/stop_closing_loop` true from 6 s to 7 s; output stamps from `hypha topic echo -p`):

| Interval | Output |
|---|---|
| 0.0 to 1.8 s | navigation (0.5, 0) |
| 1.8 to 3.7 s | joystick (0, 1.0): navigation (priority 10) is suppressed |
| 3.7 to 5.8 s | no output for 0.56 s after the joystick stopped (its silence_ms is 500), then navigation |
| 5.8 to 7.0 s | no output: `loop_closure` (priority 200) engaged |
| 7.0 to 8.9 s | navigation again |

## Performance

Each run: the production node, navigation and joystick published by the scratch probe, outputs captured with
`hypha topic echo -p /twist_mux/cmd_vel`, inputs captured the same way on `/nav_vel` and `/joy_vel`. CPU is
the second sample of `top -l 2 -s 2 -pid <pid>`; resident memory is `ps -o rss= -p <pid>`. State counters
are from `hypha topic echo /twist_mux/state`. The output has no input of its own: the output rate, the
delivered count and the input-to-output times below are derived from these outputs, as described.

| | Run A: real rates | Run B: highest rate the probe reaches |
|---|---|---|
| Input rates | navigation 50 Hz (500 samples in 10 s), joystick 100 Hz (1000) | navigation 500 Hz (5000), joystick 500 Hz (5000) |
| Output rate | 100 Hz (1000 messages in 9.99 s): the joystick, navigation suppressed | 500 Hz (5000 messages in 10.00 s): the joystick, navigation suppressed |
| Input to output time (median; p99; worst seen) | 25 us; 0.64 ms; 4.7 ms | 19 us; 0.14 ms; 4.9 ms |
| CPU share of the node (top, one 2 s sample) | 0.4 % | 1.6 % |
| Resident memory (ps rss) | 4944 KB | 5952 KB |
| Samples lost or refused (`~/state`, all inputs) | dropped 0, rejected 0, undecodable 0 | dropped 0, rejected 0, undecodable 0 |
| Steps (`~/state` `steps`) and step time (`last_step_nanos`, `max_step_nanos`) | counter of a node that had run before | 10025 steps; last 4.25 us; max 5.5 ms (life to date) |

The input-to-output time is derived, not read from a tool. The output stamp of a cycle is later than the
stamp of the input that caused it, by 5 us to 5 ms, so the pairing is row k of the joystick input with row k
of the output (every joystick sample was forwarded). This is finding 9. The output rate is the count of rows
in `echo -p`; `hypha topic hz` on the output was not used for the numbers, because it reported "no messages
received yet" once in run A (not reproduced: 99.9 Hz on the next try).

Run B exposed the output-stamp mismatch of finding 8. Both runs are preliminary: the host was not idle.

## Findings

[hypha GAP] An input that is optional and has no limit cannot be declared
Node:        ports/twist_mux/config/twist_mux.toml (`[ports.inputs.pause]`, `loop_closure`, `joystick_lock`
             with no `silence_ms`); ports/twist_mux/src/twist_mux.cpp:LockInput::LockInput
ROS 1 use:   `timeout: 0.0` on a lock: "not used". The lock may stay silent, it never expires, and it holds no
             data before its first message (the default `Bool` is false: free).
hypha today: `advisory` and `unsupervised` exclude each other (cpp-api.md section 5.3, "start() fails"), and an
             `unsupervised` input counts for health (the table in section 5.3). An optional input with no
             limit cannot be written.
Impact:      the three untimed locks count for `~/state`. Until each has published once, the node is WAITING, as
             for a missing input. In ROS the node had no health. The outputs are right; the state is not.
Evidence:    Start with the production TOML and no lock traffic: `hypha topic echo /twist_mux/state` shows
             `state: 1` and `verdict: 1` for `/pause_navigation`, `/stop_closing_loop` and `/joy_priority`. After
             each lock is published (`topic_probe bool 2 2 false`): `state: 0`.
Proposal:    a tag that makes an input optional and without a limit, not counted for health (for example
             `advisory` together with `unsupervised`), so that the ROS `timeout: 0.0` input has a declaration.

[hypha GAP] ugly: a lock with no limit and a lock with a limit look the same before their first sample
Node:        ports/twist_mux/src/twist_mux.cpp:LockInput::LockInput (reads `silence_ms`) and
             LockInput::isLocked (inc/twist_mux/twist_mux.h)
ROS 1 use:   before its first message a lock with `timeout > 0` is expired (its stamp is 0), so it is locked;
             a lock with `timeout: 0.0` never expires and holds `data = false`, so it is free.
hypha today: both report `NeverArrived`, and `usable()` is false for both. The verdict is decided by the
             sample count alone (crates/hypha_cycle/src/capture.rs, `judge`: no sample gives `NeverArrived`,
             whatever the limit). `*port` throws `InputNotUsable` for both (cycle_latest.h). The only difference
             is in the table, so the node reads the framework key `silence_ms` to tell them apart:
             `hypha::config("ports.inputs." + name).optional<int64_t>("silence_ms").has_value()`. The read is
             accepted at start.
Impact:      the node holds a second copy of the rule "a lock with a limit expires", beside the framework's
             limit. Without the read, either the untimed lock locks the mux until its first message (a change of
             logic) or the timed lock is free before its first message (a change of logic). The guide's section 8
             asks not to copy framework logic; this read is the smallest copy I found, and it is listed for review.
             Tests that depend on it: `AnUntimedLockIsFreeUntilItsFirstMessage`, `ANeverArrivedExpiringLockCountsAsLocked`,
             and every bus test (the untimed locks are never published there).
Proposal:    a port query that says whether an input has a limit (for example `hasLimit()`), or a verdict for "no
             limit and no sample" that is not `NeverArrived`.

[hypha GAP] ugly: a trigger must have a limit of at most one hour, so ROS `timeout: 0.0` becomes 3600 s
Node:        test/twist_mux_test.toml (`[ports.inputs.input2]`, `silence_ms = 3600000`); the constructor of
             TwistMux (`setTrigger` on each velocity input)
ROS 1 use:   a velocity with `timeout: 0.0` never expires. After any silence it is still a candidate for the
             priority rule.
hypha today: a trigger needs a positive `silence_ms`, and an unsupervised trigger is refused (execution-model.md
             section 6.6: "a trigger that has no positive silence limit is refused at start"; cpp-api.md
             section 5.4). A limit is 1 ms to 3600 s, and `limitMax` only lowers it (cpp-api.md section 5.3).
Impact:      deviation: an input with no limit in ROS is masked after one hour of silence here. Step test
             `AnHourLimitInputIsStaleAfterAnHour` asserts the deviation. No production velocity has
             `timeout: 0.0`: the production velocities are 0.5 s, so the deviation is in the test values only.
Evidence:    `start()` of a trigger without `silence_ms` (not run; the rule is in section 6.6). The step test above.
Proposal:    allow a trigger with no limit (a sample-driven step that is never judged stale), or a limit above one hour.

[hypha GAP] ugly: a port table cannot be enumerated, so the input names are written in code
Node:        ports/twist_mux/src/twist_mux_node.cpp (`kVelocityInputs`, `kLockInputs`); the constructor in
             inc/twist_mux/twist_mux.h
ROS 1 use:   `topics:` and `locks:` are lists, and each entry's `name` is data of that entry.
hypha today: a port is named by its code (`[ports.inputs.<name>]`, cpp-api.md section 9, "Port tables"). A
             list of tables (`[[name]]`) is the only enumerable form, and a port needs a named table, not a list
             entry. diagnostic_aggregator found the same thing (its report, finding "Arrays cannot sit in a table
             list"). The inputs of this node are therefore a list of names in `main`, and the same names are
             repeated in the TOML tables.
Impact:      the binary is tied to its deployment's names. With the test values under the production binary:
             `node failed in application construction: hypha: required parameter not set: ports.inputs.navigation.priority`,
             exit 78 (negative check D). The test binary is the same code with its own names.
Evidence:    the negative check above; `grep -rn 'kVelocityInputs' ports/twist_mux` shows the list.
Proposal:    a function that lists the names of a port table (`config().tableNames("ports.inputs")`), so the node
             reads its inputs from the file. Until then the name list stays in `main`.

[hypha DOCS] The docs do not give the verdict of an unsupervised input before its first sample, nor whether the application may read `silence_ms`
Node:        ports/twist_mux/src/twist_mux.cpp:LockInput (finding 2)
ROS 1 use:   as finding 2.
hypha today: cpp-api.md section 5.3 says an input with no limit is "never stale", and execution-model.md section 6.4
             says it "never logs `never arrived`". Neither says that its verdict is `NeverArrived` (so `usable()` is
             false) before its first sample. Section 9 says framework keys "are never application keys", and no
             sentence says whether reading one is allowed. The answers were in `crates/hypha_cycle/src/capture.rs`
             (`judge`) and in the test run.
Impact:      I read the Rust source to learn the verdict, and tested the read on the bus.
Evidence:    `AnUntimedLockIsFreeUntilItsFirstMessage` asserts `NeverArrived` for an untimed lock; the state at start
             (finding 1) shows verdict 1 for the three untimed locks; the read of `silence_ms` is accepted (start
             and the bus run succeed).
Proposal:    say both facts in section 5.3 and section 9.

[hypha DOCS] The run-time form of the tags is documented only in a header comment
Node:        ports/twist_mux/src/twist_mux.cpp:LockInput (`hypha::unsupervised(!this->expires)`)
ROS 1 use:   a lock's limit is known only when the file is read, so the tag must be a run-time value.
hypha today: cpp-api.md section 5.3 calls the options "tags in its declaration" and shows no run-time form. The
             `operator()(bool)` form, `tag(bool)`, is in the comment at the top of `.sdk/include/hypha/options.h`,
             and `unsupervised(false)` is accepted.
Impact:      I found the form in options.h. A reader of section 5.3 would write two constructors.
Evidence:    the port compiles with `hypha::unsupervised(!this->expires)`; a lock with `silence_ms` expires and one
             without does not (step tests above).
Proposal:    one line in section 5.3: "a tag may be given as `tag(flag)` from a run-time value".

[hypha DOCS] The guide does not say what a ROS input with `timeout: 0.0` becomes
Node:        ports/twist_mux/config/twist_mux.toml (the untimed locks); ports/twist_mux/UPSTREAM.md
ROS 1 use:   `timeout: 0.0` means "not used" (the file's own comment): the input has no age limit.
hypha today: section 2.1 says to replace a timeout with `silence_ms`, "carry the old timeout's value", and to delete
             the timeout parameter. Section 9 says "every input port has a `silence_ms`". Section 7 and section 5.3
             do not connect them. With `timeout: 0.0` the value to carry is 0, and 0 is refused as a `silence_ms`.
Impact:      the two rules together do not say what the port is: I chose `unsupervised` (finding 1, finding 2),
             and the guide does not list that choice.
Evidence:    the checklist box "Every input port has a silence_ms" cannot be checked for the three untimed locks.
Proposal:    a row in section 2.1: "a timeout of 0.0 (no limit): `unsupervised`, with no `silence_ms`".

[hypha DEFECT] In host time the output's stamp is not the stamp of the trigger sample that caused it
Node:        ports/twist_mux/src/twist_mux.cpp:TwistMux::step (the output sent by `velocityCallback`)
ROS 1 use:   the command is stamped when it is sent; the time from its input is the latency of the node.
hypha today: execution-model.md section 6.6 item 2: "`CycleTime::now` is the framework send time T of the trigger
             sample", and the outputs of the step carry that time (section 6.6 states it for simulated time, and
             item 2 gives `CycleTime::now` for both). tools.md (`echo -p`): `%time` of a cycle output is "the step's
             time for a cycle output".
Expected:    the `%time` of the output equals the `%time` of the trigger sample that caused it.
Actual:      in the joystick-only run on the host clock, 0 of 300 output stamps equal their input's stamp (repeated
             after `hypha clean`); each output is later, by 12 us (min), 25 us (median) and 27 ms (max). Run B
             earlier: 0 of 5000, 5 us to 5 ms later.
Impact:      the stamp of a command does not name the sample that caused it, and the latency of the node cannot be
             read from the stamps as the docs suggest. Finding 9 uses the difference.
Evidence:    `topic_probe /joy_vel twist 100 3 0.0 1.0` on the bus of the production node; `hypha topic echo -p
             /joy_vel` and `hypha topic echo -p /twist_mux/cmd_vel`, rows paired by order: `0 of 300` equal.
Proposal:    either the output takes the trigger's stamp, or the docs say that the output stamp is the step's wall
             clock in host time.

[hypha GAP] No tool gives the time from an input sample to the output it causes
Node:        the whole node: `/joy_vel` (or `/nav_vel`) to `/twist_mux/cmd_vel`
ROS 1 use:   the latency of a velocity command, measured by a reader of the topics.
hypha today: `hypha topic echo -p` gives each message's stamp and `~/state` gives step durations (`last_step_nanos`,
             `max_step_nanos`), but the step's own duration is not the sample-to-output time, and no tool pairs an
             input with the output it caused. `hypha record` keeps the receive time of each message (its MCAP log
             time), but no tool here reads it back as a table.
Impact:      the input-to-output numbers in the Performance section were derived from two `echo -p` captures,
             paired by order. Not a Hypha tool.
Evidence:    the Performance table; finding 8 for why the stamps cannot give it directly.
Proposal:    a tool that reports, for each output, the age of its causing sample at send (or the sample's receive time
             in `echo -p`).

[hypha GAP] ugly: an idle advisory input logs WARN at each change of its judgement
Node:        the velocity inputs (`advisory`, ports/twist_mux/inc/twist_mux/twist_mux.h)
ROS 1 use:   an idle velocity input is normal; ROS logs nothing for it.
hypha today: execution-model.md section 6.4: each change of the judgement is logged, and the WARN level is fixed in the
             table ("usable -> stale | WARN"); an advisory input's line only ends in " (advisory)". No option sets its level.
Impact:      each time the navigation or joystick input pauses, one WARN line is written. In a deployment with an idle
             joystick the log has one WARN per pause. Seen at start: four WARN lines for the idle velocity inputs.
Evidence:    perf_node log: `input 'navigation' (/nav_vel) is stale: newest sample is 509 ms old, silence_ms = 500 (advisory)`.
Proposal:    an INFO level for the judgement of an advisory input (it counts for no health), or a `level` key for an input.

## Not finished

- Step 7 item 7: the ROS comparison (`scripts/compare-ros.sh` needs Docker and the ROS image; not run).
- Step 8: `hypha launch` was not run on `config/twist_mux.units.toml`; the file exists and is installed.
- Checklist boxes OPEN: the logic diff (explained above), `silence_ms` on untimed locks (finding 1), the approval of the
  stale-input response (ask the user).
- User decisions needed: (a) the parse-error change (upstream kept going with fewer inputs; the port exits 78); (b) the
  priority range refusal in place of the clamp; (c) the stale-input response (no output, as upstream); (d) the velocity
  timeout 0.0 at one hour (finding 3).
- Input-to-output time: derived (Performance), not measured by a tool (finding 9).
- Not verified: `SIGINT` stop (exit code); a non-zero `priority` of a lock in the tie order of the production
  joystick/tablet pair (both 100; the order is the construction order, not tested).

## Done means

`HYPHA_DOMAIN=port_twist_mux scripts/build.sh twist_mux`: exit 0.

```text
Test project /Users/vitpe/git/Hypha-playground/build/twist_mux
    Start 1: twist_mux_step_test
1/2 Test #1: twist_mux_step_test ..............   Passed    0.01 sec
    Start 2: twist_mux_bus_test
2/2 Test #2: twist_mux_bus_test ...............   Passed    2.55 sec

100% tests passed, 0 tests failed out of 2
```

Compiler warnings: none (`-Wall -Wextra -Wpedantic`). The suites pass three runs in a row.

```text
$ grep -rnE '#include <ros/|ros::|catkin' ports/twist_mux --include='*.h' --include='*.cpp' --include='*.hpp' --include='CMakeLists.txt'
(no output; exit 1)
```

METRICS (`ports/twist_mux/METRICS`):

```text
upstream_lines=893
glue_removed=708
glue_added=434
logic_changed=14
agent_model=haiku
```

How they were computed: `upstream_lines` is `wc -l` of the 9 in-scope C++ files (`src/twist_mux.cpp`,
`src/twist_mux_node.cpp`, `src/twist_mux_diagnostics.cpp`, and the six headers of `include/twist_mux/`).
Kept verbatim by `diff`: 86 lines of `src/twist_mux.cpp`, 27 of the node, 58 of `twist_mux.h`, 171 in all.
`glue_removed` = 893 - 171 (lines not carried over unchanged, including the whole dropped files) - 14 (the
dead function, counted in `logic_changed`) = 708. The diff reports the logic of `topic_handle.h` (about 25 lines:
`hasExpired`, `isMasked`, `isLocked`, `callback`) as removed, although it moved into the node. `glue_added` = `wc -l` of
the port's non-test source, CMake and TOML files (`src/*.cpp`, `inc/twist_mux/*.h`, `CMakeLists.txt`,
`config/*.toml`) = 434. `logic_changed` = 14 (the removed dead function).
