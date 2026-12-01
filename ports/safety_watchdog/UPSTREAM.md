# Upstream: safety_watchdog

None. There is no ROS package behind this port: a robot's launch file puts a supervisor of this kind
beside `twist_mux` (a heartbeat or diagnostics monitor that publishes a lock), and the stack of the
2D navigation milestone has none. It is written here, to use what Hypha has for the job: the
`hypha_msgs/NodeState` that each node publishes on `~/state` (every second under `runNode`).

## What it uses

| SDK feature | Where |
|---|---|
| a typed wildcard input, `Arrivals<hypha_msgs::NodeState>` on `/*/state` | `watch_all`: every node the bus has when the watchdog starts. A wildcard resolves once, and reads one sample a step (Hypha #359) |
| a literal-topic input made from the parameter file, `/<node>/state` for each name of `watch` | the nodes that must be there; follows a publisher that starts later, which a wildcard does not |
| `hypha::newestOnly` | on each of those: only the newest state of a node matters |
| the inputs of `hypha_msgs/NodeState` (`RequiredInput`: `verdict`, `stagnant`, `ignored`) | the problem line names each input that makes a node `DEGRADED` or `WAITING`: never arrived, stale or stagnant; an ignored one is not named |
| `hypha::listNodes()` of `raw_api.h` | `registry_period_s`: a node that is not alive is gone at once, not after `state_timeout_s`; it is a call that can take long, so it is read once a second by default and an exception from it leaves the states to judge |
| `hypha::DiagnosticUpdater` | the task "Watched nodes": ERROR while a node is a problem (named with the inputs and the check that make it so), WARN while locked and waiting for the release time, OK; it is also a check of the watchdog's own `~/state` |
| a latched `Output<std_msgs::Bool>` in every step | `/safety_lock`: the last value for a late `twist_mux`, and a message every 100 ms for its `silence_ms` |

## twist_mux

`ports/twist_mux` makes a lock input `safety` when its parameter file has `[ports.inputs.safety]`
(commented out in `config/twist_mux.toml`; without the table nothing changes): priority 255, so it masks
every velocity input, and a `silence_ms`, so that a lock that goes silent is locked (twist_mux's rule for a
lock that expires). A watchdog that crashes, or hangs, stops the robot.

## What is judged

A node is a problem when its state is `DEGRADED` (the rule of `~/state`: an input stale or stagnant, or a
check at `ERROR` or `STALE`), when it is `WAITING` and `lock_on_waiting` is set, when it has said nothing for
`state_timeout_s`, when it is not alive in the registry, or, for a node of `watch`, when it has not reported in
`startup_grace_s`. The lock is set in the step that finds a problem; it is released after `release_after_s`
with none, and the watchdog starts locked, until the nodes have been healthy that long.

## Tests

`test/test_safety_watchdog_step.cpp` (`StepHarness`, with a registry the test writes: the lock and its
release, a degraded node with its faulty inputs and the check named, a waiting one with the inputs that
never arrived, silence, a node that never reports, the registry, a
registry that fails, `lock_on_waiting`, `watch_all` with `ignore` and the watchdog's own state, the lock in
every step, refused configurations, the shipped file) and `test/test_safety_watchdog_bus.cpp` (the
installed binary as a process of its own, `twist_mux` and the fake nodes in the test process: velocity
flows while the nodes are healthy; stops when one degrades, and again when it is healthy; stops when
one goes silent; stops when the watchdog is killed. `hypha::introspect()` shows twist_mux's lock as a
required input on `/safety_lock` with its silence limit, and `hypha::nodeState()` shows that input usable,
then stale once the watchdog is dead; the watchdog process's own manifest, latched on `~/introspection`, shows
that it reads the state of each watched node and sends the lock).

A process reads one parameter file and one node name, so the bus test runs the watchdog as a child
process and cannot host both in one.
