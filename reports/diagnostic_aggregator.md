# diagnostic_aggregator: port report

Status: FINISHED WITH OPEN ITEMS. The port builds, its five test cases pass, and it runs on the bus
(Step 7) except the ROS comparison. No BLOCKER is open. Open items are listed in the checklist and in
"Not finished". One feature is left out on purpose: the `add_diagnostics` service (issue #132).

Environment facts that bear on this report:

- `HYPHA_COMMIT` names `f8572bf`. The checkout `../Hypha` was at `1774e9f` when the run began and at
  `de52cd7` when it ended (someone committed to it during the run). The installed SDK in `.sdk/` was
  not built from a recorded commit, so I cannot say which commit the binaries came from. API names
  were checked against `.sdk/include`, as the brief requires; the docs were read from the checkout.
- Upstream: `noetic-devel`, commit `e0c1bee` (see `ports/diagnostic_aggregator/UPSTREAM.md`).

## Decisions

- **Target: `hypha::CycleNode` at a rate.** Rule: guide section 10.1, row "Its work runs from a
  timer". The timer work of the node is `publishData()`, which runs at `pub_rate`. The one callback,
  `diagCallback`, does work for each message and publishes nothing, so it becomes an `Arrivals` port
  (Step 2, row "does work for each message"). The node owns no thread. It is not an `ApplicationNode`:
  no callback publishes on an input, and nothing is written by a worker.
- **Ports** (`inc/diagnostic_aggregator/aggregator.h`): `diagnostics` (`Arrivals<DiagnosticArray>`,
  `perStep(32)`, the maximum under the default policy, see Finding 2); `diagnostics_agg` and
  `diagnostics_toplevel_state` (`Output`s, one send each per step). Topics in
  `config/diagnostic_aggregator.toml`: `/diagnostics`, `/diagnostics_agg`, `/diagnostics_toplevel_state`
  (the ROS topic names, absolute).
- **`silence_ms = 5000` on `diagnostics`.** Choice, not a rule: the ROS node has no input-level timeout.
  The 5 s is the per-item default timeout of the analyzers, so it is the aggregator's own horizon. The
  step does not read the verdict: a silent `/diagnostics` makes `~/state` DEGRADED, and the outputs
  go on as in ROS (each item goes stale by its own timeout). **The response is not approved**; see the
  checklist.
- **`pub_rate` becomes `[cycle] rate_hz = 1.0`** (the ROS default; the ROS launch of the tests is not
  in the repository). One value, one key.
- **`base_path`, `other_as_errors`**: top-level keys, read with `hypha::config().optional<T>(key, fallback)`
  where the fallback is the ROS default (`""`, `false`). The ROS defaults of the analyzers (`path` is
  required; `timeout` 5.0, `num_items` -1, `discard_stale` false) are kept as `optional` fallbacks, the
  same values, in `GenericAnalyzer::init`.
- **Analyzer tree → TOML** (replaces pluginlib). The ROS namespace `analyzers/<name>/...` becomes a named
  table `[analyzers.<name>]`, with the ROS keys unchanged (`type`, `path`, `contains`, ...). The list
  of names, which in ROS was the map's key set, is the top-level array `analyzer_names`, because a table
  cannot be enumerated and a `[[analyzers]]` list cannot hold arrays (Finding 1). A group's children
  are `[analyzers.<group>.analyzers.<name>]`, listed by `[analyzers.<group>] analyzer_names`, so
  `AnalyzerGroup` nests in TOML. Every list-valued key (`contains`, `expected`, ...) is a TOML array
  even when it has one entry; a bare string is refused at start with exit 78 (`is not a list`).
- **Type strings** are the bare class names (`GenericAnalyzer`, `DiscardAnalyzer`, `DowngradeAnalyzer`,
  `IgnoreAnalyzer`, `AnalyzerGroup`). `createAnalyzer()` in `src/analyzer_group.cpp` is the compiled-in
  table, a switch over the five names. Dropped: the `diagnostic_aggregator/` package prefix, its
  deprecation warning for an unqualified name, the `LibraryLoadException` branch, and the "pluginlib
  returned NULL" branch (the switch cannot throw, and its NULL is the unknown type, which keeps the
  ROS path: log and continue). `OtherAnalyzer` is not a type, as upstream.
- **`DowngradeAnalyzer`** is not in the brief's list of scope classes, but it is compiled into the
  upstream library and listed in `analyzer_plugins.xml`. I ported it with the others.
- **Output order**: the TOML order of `analyzer_names`. ROS iterated the parameter map in key order.
- **Glue removed**: `PLUGINLIB_EXPORT_CLASS` (3), `getParamVals` (XmlRpc, 38 lines, with its doc
  comment: its replacement, `optionalArray`, accepts arrays only, so the comment is false), the
  `Analyzer params` debug dump (`toXml`), `ros::NodeHandle` in every `init`, the mutex and its comment
  ("lock the whole loop ... during it"; the braces around the loop went with it), the bond path
  (`addDiagnostics`, `bondBroken`, `bondFormed`, `bonds_`, `BondIDMatch`) and the three `AnalyzerGroup`
  methods only that path called (`addAnalyzer`, `removeAnalyzer`, `resetMatches`; "No dead code").
  The comment "Loads Analyzer plugins in namespace" moved to `createAnalyzer`.
- **`add_diagnostics` (`/diagnostics_agg/add_diagnostics`)**: not ported. One comment in
  `inc/diagnostic_aggregator/aggregator.h` names issue #132.
- **Time**: `ros::Time` becomes `hypha::Time` in `StatusItem` and `GenericAnalyzerBase`, where the
  logic measures time; `toSec()` becomes `seconds()`; `ros::Time::now()` becomes `hypha::now()`, which
  inside a started cycle step returns `CycleTime::now` (cpp-api §5.4). `header.stamp` of the aggregate
  is `time.stamp`. The item's stamp is therefore the step's time (Finding 4).
- **The stamp check** (`checkTimestamp`): `header.stamp.toSec() != 0` becomes
  `fromRosTime(stamp)`, and an empty result (`nsecs` of a second or more) counts as set, as `toSec()`
  did. The warning is `if (result.second) HYPHA_LOG_WARN(...)`, which is `ROS_WARN_COND` exactly
  (the guide maps it to `WHEN`, which differs: Finding 10).
- **Logging**: `ROS_*` to `HYPHA_LOG_*` with `std::format` strings (`%s` to `{}`; braces of the
  messages doubled). `ROS_ASSERT_MSG` became a `throw std::logic_error` (Finding 5).
- **`main`** is one `hypha::runNode` call. The `try`/`catch` with `ROS_FATAL`/`ROS_BREAK` went: runNode
  maps exceptions to exit 70.
- **Ports are public members** of `Aggregator`, as the cycle examples do, so the tests can drive them.
- **Boost** stays in the logic (`boost::shared_ptr`, `boost::regex`), as the guide allows. The build
  needs Boost.Regex (`find_package(Boost COMPONENTS regex)`), which is installed.
- **Checks on the header stamp and counters are unchanged**; no range check was added (the ROS node had none).

Files: the port copies the upstream files and edits them (`cp`, then small edits); the three files
with the most change are `aggregator.h` and `aggregator.cpp` (the Aggregator becomes a CycleNode) and
`analyzer_group.cpp` (the loader). Line counts are in `ports/diagnostic_aggregator/METRICS`.

## Checklist (guide section 9)

Legend: [x] done with evidence, [~] partly, [ ] open.

- [~] **Logic files have no diff, except the edits of section 5.** Evidence: `METRICS` (`logic_changed=0`).
  The logic lines of `status_item`, `generic_analyzer_base`, `generic_analyzer` (the stale rule, the
  chaff rule, the expected items, the timeouts), `discard`, `ignore`, `downgrade`, `other_analyzer` and
  `analyzer_group` (the child loop) are unchanged except section 5 tokens. Changed in logic: the
  `checkTimestamp` expression (`toSec` to `fromRosTime`; section 5) and the `(now - x).toSec()`
  expressions (section 5).
- [~] **No file was reformatted. No comment was removed.** Not reformatted (only the lines changed,
  plus the de-indented loop of `diagCallback`, whose braces went with the mutex). Comments removed, all
  about the removed glue: the mutex comment in `diagCallback`; the `getParamVals` doc comment; the bond
  comments in `aggregator.h` (`addDiagnostics`, `bondBroken`, `bondFormed`, `bonds_`, `BondIDMatch`);
  the "Analyzer params" debug line; the `analyzer_loader_` comment (moved to `createAnalyzer`); the
  `pluginlib` mention in the analyzer doc comments (rewritten, not removed).
- [~] **Every test that existed before exists and passes.** Four of the five upstream test cases are
  re-expressed and pass (`ctest`: 5 of 5, below). Not ported: `test/add_analyzers_test.py` (with
  `test/launch/test_add_agg.launch`), which tests the `scripts/add_analyzers` tool and the
  `add_diagnostics` service (#132). The cases of `test/launch/test_script_add.launch` go with it.
- [x] **The step has tests for usable, stale and never-arrived inputs, positive and negative.**
  `test/aggregator_test.cpp`: usable (`DiagPubInputGivesTheAggregateOfTheUpstreamTest`), never arrived
  (`AStepWithNoInputStillPublishesTheAggregate`), stale (`AStepWithAStaleInputStillPublishesTheAggregate`).
  The verdict does not change the output (see the open box on the response). Negative cases of the
  items: `discard_stale_test.cpp` (an item that stops is discarded), `expected_stale_test.cpp`
  (an expected item that stops is reported Stale, not missing).
- [x] **No ROS header, `ros::` name or catkin call remains.** Evidence: the grep of the brief prints
  nothing (exit 1).
- [x] **Every topic comes from `[ports.*]`.** The code names no topic (the only `"/diagnostics"` is in a
  comment). The probe `test/diagnostics_probe.cpp` names `/diagnostics` in its own code: it is a bus
  peer, not the node.
- [~] **Every tuning value comes from the TOML file; each value is checked for range.** Read from TOML:
  `rate_hz`, `base_path`, `other_as_errors`, the analyzer keys. Not range-checked: the ROS node had no
  range rule for them, and no rule was invented. Open: `timeout` and `num_items` could take a
  `constraints::positive()`-style check if the upstream authors want one.
- [x] **Every input port has a `silence_ms`.** `diagnostics`: 5000 (see Decisions for the basis).
- [~] **No input has an age limit besides `silence_ms`.** The per-item timeouts (`timeout` of each
  GenericAnalyzer, default 5 s) remain as logic on `hypha::now()`, because they judge names inside one
  topic, not the topic (Finding 3). Open: a decision on whether the upstream per-name rule is kept as
  is.
- [ ] **The response to each missing or stale input is explicit and approved.** The step reads no
  verdict; `NeverArrived` and `Stale` give the ROS behaviour (publish the aggregate each period). The
  response is a choice that the user has to approve (guide section 7: "ask which output is safe").
  Open.
- [x] **`main` only calls `hypha::runNode`.** Evidence: a second argument exits 2 (`usage:
  diagnostic_aggregator [parameter_file]`).
- [x] **The logged snapshot shows the expected topics and period.** `hypha topic echo
  /diagnostic_aggregator/introspection --count 1`: the three ports with their topics; cycle
  `diagnostic_aggregator` with `period_nanos 1000000000`; `input_bindings` with
  `max_samples_per_iteration 32`, `silence_nanos 5000000000`, `subscriber queue_depth 32`.
- [~] **Step 7 was done on the bus; the results are recorded** (see "Run on the bus"). Not done: the
  comparison with the ROS node (guide Step 7.7). `compare-ros.sh` needs Docker, and no ROS comparison
  was run.
- [~] **A `hypha launch` unit and an installed TOML file exist.** `config/diagnostic_aggregator.units.toml`
  is written with the placeholder paths of the guide and not started (`hypha launch up` was not run).
  The install rule copies `config/` to `share/hypha-ports/diagnostic_aggregator`; `cmake --install` was
  not run.
- [~] **Every blocker, gap, defect and documentation fault is reported. No blocker is open.** The
  findings below are reported. No BLOCKER was found for the aggregator's own logic. The service
  `add_diagnostics` is the known gap of issue #132, left out.

## Run on the bus (Step 7)

All runs used `HYPHA_DOMAIN=port_diagnostic_aggregator`, the installed config, and
`build/diagnostic_aggregator/aggregator_node ports/diagnostic_aggregator/config/diagnostic_aggregator.toml`.
The input was `build/diagnostic_aggregator/diagnostics_probe <seconds> <rate_hz>`, the bus peer that
publishes the input of `diag_pub.py`.

| Item (guide 7) | Result |
|---|---|
| 1. start | runs; `Got analyzer name: motors` logged; exit by SIGTERM: 0 |
| 2. introspection matches the TOML | `hypha topic echo /diagnostic_aggregator/introspection --count 1`: topics, `cycle.rate_hz 1`, period 1 s, `perStep 32`, `silence 5 s` as in the file |
| 3. `hypha topic list` | lists `/diagnostics_agg`, `/diagnostics_toplevel_state`, `/diagnostic_aggregator/state`, `/diagnostic_aggregator/introspection` |
| 4. no input: WAITING | `state: 1`, `/diagnostics` `verdict: 1` (NeverArrived); outputs at 1 Hz |
| 5. input runs: INPUTS_USABLE | `state: 0`, `verdict: 0`; `hypha topic hz /diagnostics_agg`: 0.999 Hz; `hz /diagnostics` (input): 0.990 Hz |
| 6. input stops: DEGRADED | after 5 s silence: `state: 2`, `verdict: 2`, log `is stale: newest sample is 5637 ms old`; outputs continue at 1.000 Hz; `/Motors` reported Stale |
| 7. compare with ROS | not done (see the checklist) |
| 8. negative starts | missing `[ports.inputs.diagnostics]`: exit 78 (`input 'diagnostics': NotAvailable`); `other_as_errors = "false"`: 78 (`parameter 'other_as_errors' ... another type`); `silence_ms = "5000"`: 78 (`key 'silence_ms' has another type`); `contains = "motor"`: 78 (`is not a list`); a second argument: exit 2 |
| 9. stop | SIGTERM ends the node with exit 0 (Ctrl-C was not tried in a terminal: background jobs of a non-interactive shell ignore SIGINT) |
| extra: unread key | `[analyzers.prefix4] path` without `unused`: exit 78, `unread parameter(s): analyzers.prefix4.path`; with `unused = ["analyzers.prefix4.path"]`: the node runs (see Finding 7 and 8) |

## Findings

Each finding is in the form of guide section 8.

```text
[hypha GAP] Arrays cannot sit in a table list, so the analyzer tree is named tables plus a name list
Node:        ports/diagnostic_aggregator/inc/diagnostic_aggregator/aggregator.h (Aggregator) and
             src/analyzer_group.cpp:init (AnalyzerGroup::init, the analyzer loop)
ROS 1 use:   `analyzers:` is a map of analyzer parameter sets; each set has list-valued keys
             (`contains`, `expected`, `find_and_remove_prefix`, ...), and the map's keys are the names.
hypha today: a list of tables `[[name]]` is the only enumerable form (cpp-api section 9, "Lists");
             "An array inside an entry of a table list is refused like a nested list". The loader
             refuses it: `hypha param validate` on `[[analyzers]]` with `contains = [...]` prints
             `could not load TOML configuration ... at analyzers[0].contains: lists inside list
             elements are not supported`. A named table can hold arrays but cannot be enumerated.
Impact:      the analyzer tree is `[analyzers.<name>]` tables (array values allowed) and a separate
             top-level `analyzer_names` array that repeats each name. Each name is stated twice, once
             in the list and once as the table key. A typo in one of them is caught only by the
             unread-key check at start (the table without a listed name is never read).
Evidence:    `hypha param validate` on `[[analyzers]] name=.. contains=[..]`: refused (text above);
             the same content as `[analyzers.prefix1] contains = [...]` with `analyzer_names = ["prefix1"]`:
             valid, and the bus run reads both (`introspection`: `analyzers.motors.contains = [motor]`).
Proposal:    allow arrays in a table-list entry (the readers already read them per index; `ConfigView::list`
             and `readArray` refuse the index view), or give the configuration API a way to list the keys
             of a table (`tableKeys("analyzers")`), so the names need not be written twice.
```

```text
[hypha GAP] The /diagnostics queue is 32 samples per step under the default policy; ROS queued 1000
Node:        inc/diagnostic_aggregator/aggregator.h, the `diagnostics` port (`perStep(32)`)
ROS 1 use:   `subscribe("/diagnostics", 1000, ...)`: many publishers, a queue of 1000 messages between
             two timer ticks of `pub_rate`.
hypha today: an `Arrivals` port takes at most `perStep(n)` samples per step and queues that many
             (cpp-api section 5.4 "Queued work"; ros1 guide section 4 "Queue sizing"). The default
             policy's `maxDepth` is 32, and `perStep` above it is refused at construction (cpp-api
             section 7; guide section 4). A deeper policy is `QosOf<M>` in a header that every endpoint
             of the topic includes (section 10.5), and an endpoint that opens the topic first (a ROS
             bridge, a `hypha play`) creates it with `default`, so the deeper policy is then refused.
Impact:      the aggregator keeps at most 32 diagnostic arrays per step. Under 100 Hz input the node
             dropped 1044 samples in one 20 s window; the oldest are dropped, as the docs say. At 1 Hz
             and 20 Hz none were dropped. The loss is a counter, not a failure, but the aggregate of a
             burst is lost.
Evidence:    `hypha topic echo /diagnostic_aggregator/state --count 1`: `inputs[0].dropped: 1044` after the
             100 Hz run (cumulative; the 1 Hz and 20 Hz runs had 0); introspection `queue_depth: 32`,
             `max_samples_per_iteration: 32`; input rows counted by `hypha topic echo -p /diagnostics`
             for 20 s: 19 (1 Hz), 360 (20 Hz), 1499 (100 Hz).
Proposal:    a per-port queue size (`perStep`) above 32 is only possible with a deeper policy shared by
             every publisher; a way to state a queue for a topic in the parameter file, with a policy
             the bridge also applies, would make the ROS queue size expressible without a code change.
```

```text
[hypha GAP] Per-name staleness of one topic has no port limit; silence_ms is per port
Node:        inc/diagnostic_aggregator/generic_analyzer_base.h:report (`stale = (hypha::now() -
             item->getLastUpdateTime()).seconds() > timeout_`) and status_item.h (`update_time_`)
ROS 1 use:   each status name in /diagnostics is aged on its own; an item is reported Stale when its
             last update is older than its analyzer's `timeout` (default 5 s), and `discard_stale`
             drops it. One topic carries many names with independent ages.
hypha today: `silence_ms` belongs to a port (`[ports.inputs.<name>]`, cpp-api section 5.1, 5.3) and
             judges the newest sample of the topic. The guide (section 2.1, "Own staleness check") says
             to replace the age check with `silence_ms`. For a topic that carries many names this is
             not a replacement: the topic is fresh while one of its names is stale. Per-sample send
             times are available (`Arrivals::sentAt(index)`, cpp-api section 5.1), but no per-key limit.
Impact:      the per-name rule stays as logic on `hypha::now()` (the step's time), and the port's
             silence_ms only drives `~/state`. This is the port's largest deviation from the guide's
             Step 2 rule; the guide's checklist item "No input has an age limit besides silence_ms" is
             open for this reason.
Evidence:    `GenericAnalyzerBase::report` and the expected-stale / discard-stale tests (ctest, 2 of 5)
             pass with the per-name rule; the bus run shows `/Motors` Stale while `/diagnostics` is
             usable (`state: 0`).
Proposal:    a limit per key of a topic (for example a `keyed` port that ages each sample by a key
             the payload names), or a documented pattern for an aggregator whose inputs are many names.
```

```text
[hypha GAP] ugly: an item's age starts at the step that reads its sample, not at its arrival
Node:        src/aggregator.cpp:diagCallback (`new StatusItem(&diag_msg.status[j])` inside `step()`),
             src/status_item.cpp (`update_time_ = hypha::now()`)
ROS 1 use:   the callback stamps the item with the arrival time (`ros::Time::now()` in the subscriber
             callback), so an item's age runs from its arrival, not from the next timer tick.
hypha today: a sample is read in a step (cpp-api section 5.2: "one frozen capture of every input per
             step"); `hypha::now()` in a step is `CycleTime::now` (cpp-api section 3, 5.4). The arrival
             time of a sample is not read by the step, only its send time (`sentAt`, section 5.1).
Impact:      an item's last-update time is the step time, up to one period after its arrival (1 s here).
             Its stale time is correspondingly late, by up to one period. The aggregate itself is
             published at the same step as in ROS (the timer), so outputs are not later than ROS by more
             than the arrival-to-step wait, which is the same as ROS's timer wait.
Evidence:    not measured as a separate number. From the code: `diagCallback` runs inside `step()`.
Proposal:    a step-time clock for each item is correct for the timer design; if the item age must
             follow the arrival, use `sentAt(i)` of the sample (a send time, not an arrival time) and
             document that choice.
```

```text
[hypha GAP] ugly: no assertion macro; ROS_ASSERT_MSG became a throw, so a failure fails the step
Node:        src/analyzer_group.cpp:analyze (`ROS_ASSERT_MSG(matched_.count(...))`)
ROS 1 use:   an invariant check that aborts the process when it fails (ROS_ASSERT_MSG calls ROS_BREAK).
hypha today: no assertion macro in the SDK headers (grep of .sdk/include finds only `static_assert`).
             A step that throws fails with `Panic` and sends no output (execution-model.md section 6.3).
Impact:      the port throws `std::logic_error`. The invariant cannot fail, since `diagCallback` calls
             `match` before `analyze` for each name, but the failure mode differs from ROS's (a step
             failure, not an abort). Not run: the throw path was not exercised on the bus.
Evidence:    `grep -rn ASSERT .sdk/include/hypha*` (static_asserts only); execution-model.md section 6.3.
Proposal:    `HYPHA_ASSERT(cond, msg)` that logs at fatal and calls `failRun()` (exit 70), so an invariant
             failure is a named, counted run failure.
```

```text
[hypha GAP] No measure of the input-to-output time of a node
Node:        the whole node: `/diagnostics` to `/diagnostics_agg`
ROS 1 use:   the time from a message's arrival to the message it causes (the ROS node publishes on
             its timer; a reader measures the gap between its stamp and the output stamp).
hypha today: `~/state` gives verdicts, ages of the newest sample (`age_nanos`), counters, and per cycle
             `last_step_nanos`, `max_step_nanos` (`hypha_msgs/CycleState`). `hypha topic hz` and `bw`
             give rates. No tool gives the time from a sample's send to the output it caused.
Impact:      the performance number below was derived by me from the CSV of `hypha topic echo -p` (the
             header stamps of the input and of the output), not by a Hypha tool. The brief asks for
             this as a finding, and I did not add instrumentation to the node.
Evidence:    `hypha topic echo -p /diagnostics` and `/diagnostics_agg`, then the analysis in
             Performance. The tool list: `hypha --help`.
Proposal:    a per-cycle counter of the age of the oldest and newest sample consumed by each step, in
             `CycleState` (it is known at the step: `sentAt` and `time.now`).
```

```text
[hypha DOCS] `hypha param validate` says a file is valid that the node refuses (an unread key)
Node:        the parameter file of diagnostic_aggregator, `[analyzers.prefix4]` with `path` on an
             IgnoreAnalyzer, which never reads it
ROS 1 use:   an ignored analyzer's `path` is silently unused (IgnoreAnalyzer::init returns true).
hypha today: `hypha param validate` "Load the file as a node does: includes, ${NAME} and duplicate
             keys". The unread-key rule runs in the node (`runNode`, cpp-api section 9 "Unread keys").
Impact:      the operator's check passes a file that the node then refuses at start (exit 78).
Evidence:    `hypha param validate e3_full.toml`: `...: valid`. `aggregator_node e3_full.toml`: exit 78,
             `node failed in configuration check: unread parameter(s): analyzers.prefix4.path`.
Proposal:    `hypha param validate` runs the unread-key check against the keys the node reads, or says
             that it cannot (it does not know the reader).
```

```text
[hypha DOCS] The guide does not say how a port omits a key its code never reads
Node:        test/analyzer_loader_test.toml (`[analyzers.prefix4]`, IgnoreAnalyzer)
ROS 1 use:   a key that an analyzer type ignores is ordinary in the ROS parameter tree (IgnoreAnalyzer).
hypha today: guide section 2.3 "A parameter key that nothing read stops the node at start" and section 2.2 say
             nothing about keys read by no code on purpose. cpp-api section 9 has the answer, under "File":
             a top-level `unused = ["analyzers.prefix4.path"]` lists keys a vendored file sets and this node
             does not read; and "Keys set on purpose" (`cfg.ignore(...)` in code).
Impact:      I found the answer only in cpp-api section 9 (the guide does not point there).
Evidence:    Bus run: the file without `unused` exits 78; with `unused = [...]` it runs.
Proposal:    add the `unused` key and `cfg.ignore` to guide section 2.2 or 2.3, with the IgnoreAnalyzer case.
```

```text
[hypha DOCS] Guide section 3 says to read a YAML list with `list(name)`; for a scalar array the reader is `optionalArray`
Node:        src/generic_analyzer.cpp:init (`settings.optionalArray<string>("contains")`)
ROS 1 use:   list-valued parameters (`contains: [a, b]`, `expected: [...]`).
hypha today: guide section 3 (Step 3): "A YAML list maps to a TOML array, read with
             `hypha::config().list(name)`". `ConfigView::list` returns a `ConfigList` whose scalar
             elements are read with the key `""` (cpp-api section 9, "Lists"; config.h). For a flat array
             of scalars, cpp-api section 9 gives `requiredArray<T>` / `optionalArray<T>`, which the guide
             does not name. `list()` also refuses an indexed view (a table-list entry).
Impact:      I read the header to find that `optionalArray` gives `std::vector<T>` and an empty optional for
             an absent key. The guide's sentence leads to the wrong reader for a flat array.
Evidence:    `hypha param validate` on a `[[...]]`-nested array: refused (Finding 1). `config.h` `ConfigView::optionalArray`.
Proposal:    the guide names both readers, and says that a list inside a table-list entry is refused.
```

```text
[hypha DOCS] Guide section 5 maps ROS_WARN_COND to HYPHA_LOG_WARN_WHEN; the two differ
Node:        src/aggregator.cpp:checkTimestamp (`ros_warnings_` insert, then the warning)
ROS 1 use:   `ROS_WARN_COND(cond, ...)` writes every time `cond` is true.
hypha today: guide section 4/5 table: "`ROS_WARN_ONCE`, `ROS_WARN_COND` → `HYPHA_LOG_WARN_WHEN(condition, false, ...)`:
             writes when the condition becomes true". The macro keeps a static state per call site and writes on
             the false-to-true edge (`hypha_log/hypha_log.h`, `HYPHA_LOG_IMPL_WHEN`, `transitionPermits`). A
             condition that stays true after its first write is silent.
Impact:      with the guide's mapping, a second new warning right after the first is silent; ROS writes it. I
             wrote `if (cond) HYPHA_LOG_WARN(...)` to keep the ROS behaviour, and the guide's row is not used.
Evidence:    `hypha_log.h` lines of `HYPHA_LOG_IMPL_WHEN`; not run on the bus.
Proposal:    the guide's row says "on the false-to-true edge"; a row for "every time" that is `if (cond) HYPHA_LOG_WARN`.
```

```text
[hypha DOCS] HYPHA_LOG_MODULE_INIT must appear in a header too, and the docs say "at file scope" only
Node:        inc/diagnostic_aggregator/status_item.h (the module of every analyzer header)
ROS 1 use:   ROS_WARN etc. are usable from any inline function in any header.
hypha today: `HYPHA_LOG_MODULE_INIT(name)`: "Select the module of this translation unit. Use at file scope."
             (`hypha_log/hypha_log.h`). Inline functions in a header (`valToLevel`, `valToMsg`, the analyzer
             headers) log through the module of their translation unit, so a header that logs must
             carry the init, or every includer does. The docs do not say which.
Impact:      one init in `status_item.h`, which the other headers include. A second init in the same
             translation unit does not compile, so the choice has to be made once per tree.
Evidence:    build error without it (`no member named ...`) was not reproduced; the init in
             `status_item.h` compiles in every translation unit that includes it (ctest passes).
Proposal:    say in the log header that a header may carry the init, and how inline logging is meant to
             pick its module.
```

```text
[hypha GAP] ugly: the analyzers stamp their items in constructors, where hypha::now() is the placeholder under simulated time
Node:        src/aggregator.cpp:Aggregator() (`analyzer_group_.init`) and generic_analyzer.cpp:init
             (`addItem` for the expected names: `StatusItem(name)` stamps `hypha::now()`)
ROS 1 use:   the constructor stamps the expected items with `ros::Time::now()`, the simulated clock once
             `/clock` has run.
hypha today: guide section 5, row `hypha::now()` before the first `/clock` sample: "The placeholder zero:
             `Time` 0 ns". Under `HYPHA_USE_SIM_TIME=1` the constructor sees 0.
Impact:      not run under simulated time. The expected items start with level Stale, which the stale rule
             does not change, so the reported output should match. The ported constructor reads the clock
             where the guide says not to rely on it.
Evidence:    guide section 5 row; not run with `HYPHA_USE_SIM_TIME=1`.
Proposal:    a start-up hook that runs after the clock is valid (`started()`), or a clock read that reports
             "no value yet".
```

```text
[hypha GAP] ugly: a list parameter has no scalar-or-list reader; ROS accepted both forms
Node:        generic_analyzer.cpp:init (`contains`, `name`, `expected`, `regex`, ...)
ROS 1 use:   `getParamVals`: a parameter may be a string or a list of strings (`name: "x"` or `name: [x]`).
hypha today: `optionalArray<T>` refuses a scalar ("is not a list", exit 78 at start, bus run). `required<T>`
             reads a scalar. No reader takes either form.
Impact:      the TOML form is always an array, and a file written in the ROS form is refused. The port
             chose this; it is a loss of the ROS form, not of behaviour.
Evidence:    `analyzers.motors.contains = "motor"` (bus run, neg_scalar_list): exit 78,
             `parameter 'analyzers.motors.contains' is not a list`.
Proposal:    a reader that takes a scalar as a one-element array, or a documented rule that a list is always
             an array.
```

## Diagnostics

What the aggregator needs from the nodes that publish diagnostics (the ROS contract, kept by this port):

1. A `diagnostic_msgs/DiagnosticArray` on `/diagnostics`. Each message is a list of `DiagnosticStatus`;
   the aggregator does not look at the array's own `header` except to warn when `header.stamp` is zero.
2. For each status: a `name` that identifies the item. The aggregator matches it by exact name, by
   prefix (`startswith`), by substring (`contains`), or by regex, and builds the output path from it
   (`find_and_remove_prefix`, `remove_prefix`). The name is the key; a later message with the same name
   replaces the item's level, message, hardware id and values.
3. A `level` of 0 (OK), 1 (WARN) or 2 (ERROR). Level 3 is the aggregator's own STALE; a publisher's 3
   is treated as such.
4. Refresh: each item must be published again within its analyzer's `timeout` (default 5 s). Otherwise
   the aggregator reports it STALE, and with `discard_stale` removes it. This is per item, not per
   publisher: a publisher that sends a status once and stops is stale after its timeout.
5. A non-zero `header.stamp`. A zero stamp is logged once per distinct list of names.
6. The queue: ROS allowed 1000 messages between two ticks; here at most 32 per step (Finding 2). A
   burst above that is dropped, oldest first.
7. No ordering, sequence or age requirement of the aggregator's own. Hypha's per-frame sequence and send
   time (communication-integrity.md) protect the transport, not the item age.

Could Hypha's per-node `~/state` feed the aggregator instead of `/diagnostics`? **No.** `hypha_msgs/NodeState`
(`.sdk/include/hypha_msgs/NodeState.h`) carries one node's `node` name, `state` (0 INPUTS_USABLE, 1 WAITING,
2 DEGRADED), `inputs` rows (`topic`, `verdict`, `age_nanos`, `stagnant`, `ignored`, `dropped`, `rejected`,
`undecodable`), `cycles` rows, callback and log counters, and `sim_time`. `runNode` publishes it every
second (cpp-api section 2, "Node report"). It has no `DiagnosticStatus` content: no item name, no level
0 to 3, no message, no values, no per-item time. The aggregator's analyzers match, judge and report
items by those fields, so `~/state` supplies the node's health, not the items. Turning `~/state` into
diagnostic items would need an adapter that writes `DiagnosticStatus` messages from it; that is a shim,
which this port must not write. So the answer for the open question is: `~/state` could feed a consumer
of node health (verdicts, counters), but not this aggregator. This port's input stays `/diagnostics`.
What the port does with `~/state`: nothing. Its own `~/state` is the only place where the input's silence
shows (`DEGRADED` after 5 s of silence, bus run item 6).

## Performance

Method. Run with the installed config on the bus. Input: `diagnostics_probe` (the input of `diag_pub.py`)
at 1, 20 and 100 Hz. Each window: 20 s of `hypha topic echo -p /diagnostics` and `/diagnostics_agg` (the
CSV), `ps -o time= -p <pid>` and `ps -o rss= -p <pid>` at the start and the end of the window (CPU time
resolution 10 ms), `hypha topic echo /diagnostic_aggregator/state --count 1` at the end, and
`hypha topic hz /diagnostics_agg`. The latency numbers are derived from the CSV header stamps (the send
time of each input and the step time of each output); no Hypha tool gives them (Finding 6).

| Input (target) | Input samples in 20 s | `topic hz` on the output, min / max period | Output period (stamps, 20 outputs) | Send to output, oldest sample of a step: median / worst | Send to output, newest sample of a step: median / worst | CPU share (ps, 17 s) | RSS | `inputs.dropped` (state) |
|---|---|---|---|---|---|---|---|---|
| 1 Hz | 19 | 0.982 s / 1.018 s | 1001 ms (min 996, max 1007) | 651 / 683 ms (one sample a step) | same | 0.06 % | 3.6 MB | 0 |
| 20 Hz | 360 (about 18/s) | 0.977 s / 1.010 s | 1000 ms (min 957, max 1040) | 971 / 1002 ms | 20 / 53 ms | 0.18 % | 2.9 MB | 0 |
| 100 Hz | 1499 (about 75/s) | 0.995 s / 1.007 s | 1000 ms (min 957, max 1054) | 993 / 1053 ms | 6 / 37 ms | 0.29 % | 3.1 MB | 1044 |

Reading the numbers. The output rate is `rate_hz` at every input rate (1 Hz; the `topic hz` window is 8 outputs), and the aggregate
is published every period whether input arrives or not. The send-to-output time is bounded by one
period (1 s): a sample waits for the next step, as in ROS, where the timer publishes. Under 100 Hz the
node processed at most 32 samples per step and dropped the rest (1044 of about 1500 in the window);
the drops are the queue limit of Finding 2, not a CPU limit: the CPU share stays under 0.3 %.

Slow callbacks. The framework logged `attachment 2 callback took 11 ms` to `77 ms` (threshold 10 ms) on
the `/diagnostics` subscriber (the introspection's subscriber id 2): `slow_callbacks` 33 after the 1 Hz
window, 38 after 20 Hz, 45 after 100 Hz. The step itself was fast (an early `CycleState` snapshot:
`last_step_nanos` 0.32 ms, `max_step_nanos` 1.37 ms). The cause of the framework callback time was not isolated; it
is not in the port's code, which runs in the step.

Not measured: the comparison with the ROS node's latency and CPU (no ROS run; `compare-ros.sh` needs
Docker); the RSS at start-up; `hypha top` (interactive; `~/state` counters were used instead).

## Not finished

- The comparison with the ROS node (guide Step 7.7; `scripts/compare-ros.sh`).
- `add_analyzers_test.py` and `test/launch/test_add_agg.launch` (the `add_diagnostics` service, #132).
- The approved response to a missing or stale `/diagnostics` (the step publishes as ROS does; the user decides).
- The range checks on `timeout` and `num_items`.
- The launch unit is written and not started; the install is not run.
- Ctrl-C in a terminal (SIGTERM was used).
- `metrics/ports.csv` is not updated (the brief says not to run `measure.sh --write`).
