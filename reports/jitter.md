# Jitter of the steps of a Hypha rate cycle

Question (from `reports/compare/robot_localization.md`, "The steps of the Hypha cycle start less
regularly"): why does a rate `hypha::CycleNode` start its steps less regularly than a `ros::Timer`
(interval sd 3.9 to 4.4 ms against 1.2 to 1.3 ms at 30 Hz, in the same Docker VM)? Measured and
explained; nothing fixed. Hypha code read at
`/Users/vitpe/git/Hypha/.claude/worktrees/playground-integration` (the code of the SDK commit
`e92bcf7` in the volume is identical for `crates/hypha_iceoryx2/src/waitset`, `hypha_node/src/waitset`,
`hypha_time`, `hypha_core/src/timer.rs` and `Cargo.lock`: `git diff e92bcf7 HEAD` on them is empty).
Dependency sources: `iceoryx2` 0.10.1 crates in `~/.cargo/registry` (as `Cargo.lock` pins them).

## Short answer

- The jitter is in when the step starts. The port stamps its output with the wall clock read at the
  start of the step, not with the scheduled deadline.
- The wait is one `epoll_wait` per period, with a timeout rounded up to a whole millisecond, then a
  check of the deadline on the monotonic clock. Deadlines are on an absolute grid (no drift); a late wake-up is
  one step plus a missed-period count (no burst, no far skip).
- In this Docker VM, at 30 Hz, a bare Hypha cycle, a `clock_nanosleep(TIMER_ABSTIME)` loop and a bare
  `ros::Timer` are equally irregular when nothing else runs (interval sd 4.5, 4.6, 4.8 ms at the first
  runs). The lateness is the VM's wake-up of an idle CPU, 0 to about 10 ms. Keeping the node's CPUs busy removes it
  for `clock_nanosleep` and `ros::Timer` (median lateness 0.07 and 0.09 ms), not for Hypha (0.5 ms).
- What is Hypha's own is the rounding up to a millisecond: lateness uniform in [0, 1) ms, median 0.5 ms
  against 0.06 ms; at 1000 Hz it costs 11 to 25 % of the periods.
- Why the ROS 1 EKF of the comparison was steadier than the Hypha EKF is not settled by this
  measurement: a bare `ros::Timer` alone is as irregular as the bare Hypha cycle. See "What this does not explain".

## 1. What the stamp is, and where the jitter is

The port stamps `/odometry/filtered` with `filter_.getLastMeasurementTime()`
(`ports/robot_localization/src/ros_filter.cpp:709`, `:755`; the TF with the same `filteredStamp`, `:1078`).
The comparison sets `predict_to_current_time = true` (`compare/robot_localization/ekf.toml:20`), so at each step
`integrateMeasurements` ends with `setLastMeasurementTime(last + (now - last))` (`:913`): the stamp is
`currentTime`, which is `time.now` of the step (`periodicUpdate`, `:1065`). The port does no work before this
reading and reads no clock of its own.

`CycleTime::now` is the wall clock read by the runtime once, when the step starts, after the inputs
were drained: `hypha_node/src/cycle/tick.rs:93` (`drain_sources`), `:105` (`message_stamp`: `try_wall_now`,
`:498-504`), `hypha_cycle/src/runtime.rs:442,458` (`callback_start_nanos`, `message_stamp_nanos`);
`docs/execution-model.md:252-256` and `docs/cpp-api.md:563` say it ("the wall time at the start of the step").
It is not the scheduled time: that is `scheduled_nanos` on the monotonic clock (`tick.rs:111`) and the C++
`CycleTime` does not carry it.

Evidence, measured:

- The stamp interval and the interval between the probe's receive times have the same spread in the
  recorded comparison (`build/compare/robot_localization/hypha-paced/output.csv`): sd 3.88 and 3.98 ms
  (paced), 4.06 and 4.17 (paced-repeat), 4.45 and 4.71 (full). A stamp of the schedule would be 33.333 ms apart.
- In the bare cycle, the interval of `time.now` (wall) has sd 4.773 ms and that of the monotonic clock at the step
  entry 4.766 ms (`hypha-30-run1.csv`); `time.now` minus the entry has sd 68 us.

So the stamp is the step's start, and its jitter is the step's start jitter.

## 2. How the wait works, with file and line

Run loop of a node (`hypha_iceoryx2/src/waitset/run.rs`, `run_inner`), per turn:

1. `next_wait_slice` (`:156-170`): 1 s (`IDLE_BACKSTOP`, `waitset.rs:91`) when nothing is pending, 0 when
   something is, capped by an optional run limit.
2. `dispatcher.next_timed_wait()` (`:81-84`, `hypha_node/src/waitset/dispatch.rs:463-481`): the earliest
   host deadline over the registrations (`host_deadline`, `:626-636`: `timer.next_due()` of a host timer,
   not canceled) minus `steady_now()` (CLOCK_MONOTONIC, `hypha_time/src/sources.rs:71-83`), as a relative
   `Duration` (`:479-480`). The slice is the smaller of the two.
3. `waitset.wait_and_process_once_with_timeout(.., wait_slice)` (`run.rs:87-109`), iceoryx2
   `waitset.rs:915-954` (`reactor.timed_wait`). On Linux the reactor is `epoll`
   (`iceoryx2-cal-0.10.1/src/reactor/recommended.rs`, `reactor/epoll.rs:136-148`), which calls
   `iceoryx2-bb-linux-0.10.1/src/epoll.rs:556-565`:

   ```rust
   // the smallest time period epoll can wait is 1ms, to introduce some waiting for
   // smaller time periods we always round the timeout up to the next millisecond
   let timeout_in_ms = timeout.as_nanos().div_ceil(1_000_000) as i32;
   self.wait_impl(timeout_in_ms, event_call)          // linux::epoll_wait at :587-593
   ```

   On macOS the reactor is `select()` with a `timeval` (microseconds, `iceoryx2-bb-posix-0.10.1/src/file_descriptor_set.rs:256-263`,
   `clock.rs:128-133` truncates to us).
4. `on_timers` (`dispatch.rs:410-429`) reads `scheduling_now()` (`hypha_time/src/registry.rs:117`: `steady_now`
   on host time), `fire_due_timers` (`:137`) calls `timer_due` (`:516`) for each timer, and a due cycle runs its step in
   `run_due` -> `invoke_periodic` (`:157`, `:186`). A cycle's inputs are drained and `time.now` is read
   inside the step call (`tick.rs:93-105`).

A rate cycle's inputs have no listener: "a rate cycle's input is drained at its tick and has no listener, so its
publishers wake nobody" (`docs/features.md:75`). Measured on the EKF in the comparison (shim, below): of 1022
`epoll_wait` calls of the node in 30 s, 1020 timed out and 1 returned with an event. The run loop sleeps
one full wait per period.

Grid and late wake-up: the timer is anchored at the first run turn (`anchor_at_first_run`, `dispatch.rs:486-497`),
its deadlines are `first + n * period`. `Timer::observe` -> `Cadence::advance` (`hypha_core/src/timer.rs:90-101`,
`hypha_time/src/cadence.rs:88-114`) computes `periods = elapsed / period + 1` by one division and sets
`next = next + periods * period`: absolute grid, no drift. A late wake-up gives one step with
`missed = periods - 1` (`timer.rs:95-96`, `dispatch.rs:153-157,552-570`), and `scheduled_nanos` the latest expired
grid point. No catch-up burst, no step-by-step catch-up, no skip past the next grid point after now.
(`docs/execution-model.md:296-313,806-816` say the same.) The period is `int(1e9 / rate)` ns
(`cycle.h:periodFromHz`), 33 333 333 ns at 30 Hz.

`ros::Timer` (roscpp, header in the image `/opt/ros/noetic/include/ros/timer_manager.h`): one timer thread,
`timers_cond_.wait_until(lock, end_tp)` with `end_tp` the absolute `next_expected` as a `system_clock` time point
(`:596-604`, `sleep_end = info->next_expected` at `:567`), then the callback goes to the callback queue and a spinner thread
runs it. `updateNext` (`:432-451`): `next_expected += period` per call (absolute grid); if the timer is more
than one period behind, `next_expected = current_time` (`:446-451`): the grid is rebased, no missed count.
Different late-wake policy, same absolute-deadline idea; the wait is nanosecond-exact, Hypha's is millisecond-rounded.

## 3. Measurements

Built and run as the comparison runs the node: Docker VM (Docker Desktop, linuxkit 7.0.14, aarch64, 10 CPUs,
`CONFIG_HZ=1000`, high-resolution timers on), container with `--cpuset-cpus 2,3,4,5`, the node under
`taskset -c 2,3` (ROS 1: roscore on 4,5), the builder image
`hypha-builder:7e0b6c31bec7-arm64` and the cached SDK volume `hypha-playground-sdk` (commit `e92bcf7`), 30 s
each, one program alone in its container. Files: `compare/jitter/` (below). Lateness = entry minus
scheduled, in ms. For the Hypha cycle the scheduled time is not available to a C++ step, so the grid is
inferred (the step's index plus the periods missed so far, times the period, from the earliest wake-up seen): the
lateness is a lower bound by that earliest wake-up's own lateness. For `clock_nanosleep` and `ros::Timer` it is exact
(`ros::TimerEvent::current_expected`). Interval sd is the population sd of consecutive entries (CLOCK_MONOTONIC).
CPU is user + system of the process over the run (`getrusage`). `missed` is the sum of `CycleTime::missed`.

The host's 1-minute load (macOS `uptime`) was above 4 at almost every run, 3.9 to 20 (the machine is busy
with other sessions; I waited about 10 minutes, it came below 4 once, for the first Hypha run, and rose again).
The run is on the same VM with other host work; run-to-run differences in the tails are of the order
of the differences between programs, so the tables below give the load of each run.

### 3.1 Idle VM (nothing else on the node's CPUs)

| program | rate | host load | late median / p99 / max [ms] | interval sd [ms] | interval min / max [ms] | CPU | missed periods |
|---|---|---|---|---|---|---|---|
| Hypha bare cycle | 30 Hz | 3.87 | 4.59 / 10.96 / 14.37 | 4.511 | 21.70 / 44.89 | 0.28 % | 0 |
| clock_nanosleep abs | 30 Hz | 5.36 | 4.33 / 10.21 / 13.37 | 4.580 | 23.02 / 43.39 | 0.15 % | 0 |
| ros::Timer | 30 Hz | 4.54 | 3.27 / 15.03 / 37.59 | 4.760 | 0.41 / 66.12 | 1.11 % | - |
| Hypha bare cycle (run 2) | 30 Hz | 12.04 | 2.93 / 8.54 / 17.68 | 2.526 | 16.94 / 47.12 | 0.34 % | 0 |
| clock_nanosleep abs (run 2) | 30 Hz | 14.73 | 2.65 / 8.42 / 26.25 | 2.776 | 9.33 / 57.16 | 0.23 % | 0 |
| ros::Timer (run 2) | 30 Hz | 18.33 | 2.86 / 8.29 / 32.21 | 3.135 | 1.90 / 65.39 | 0.93 % | - |
| Hypha bare cycle | 100 Hz | 4.06 | 2.46 / 5.71 / 7.94 | 2.025 | 2.67 / 20.43 | 0.57 % | 1 |
| clock_nanosleep abs | 100 Hz | 4.52 | 2.03 / 5.05 / 13.04 | 2.034 | 1.10 / 22.75 | 0.42 % | 0 (3 of 3000 skipped by the loop) |
| Hypha bare cycle | 1000 Hz | 4.13 | 0.456 / 0.990 / 2.769 | 0.357 | 0.002 / 14.19 | 2.38 % | 7684 of 30002 (25.6 %) |
| clock_nanosleep abs | 1000 Hz | 4.07 | 0.406 / 1.629 / 11.56 | 0.358 | 0.095 / 12.21 | 1.57 % | 0 (963 of 30000 skipped by the loop, 3.2 %) |

(The clock_nanosleep loop skips to the next grid point after a late wake-up, as the timer does; its table
`missed` is the periods it skipped, counted from the rows.) The ROS 1 timer was run at 30 Hz only, as asked.

At 30 Hz and at 100 Hz the three are the same distribution, wide and smooth (the histogram at 100 Hz:
lateness from 0 to 5 ms, median 2 to 2.5). The Hypha distribution is not quantized to a millisecond in this state
("late mod 1 ms" is flat).

### 3.2 The VM's CPUs kept busy (a diagnostic, not the comparison's setting)

A `nice -n 19` busy loop on each of the CPUs 2 and 3 (`JITTER_SPIN=1` in `run.sh`), so the VM's CPUs never idle
and a woken node thread preempts it at once.

| program | rate | host load | late median / p99 / max [ms] | interval sd [ms] | CPU | missed |
|---|---|---|---|---|---|---|
| clock_nanosleep abs | 30 Hz | 20.34 | 0.066 / 0.342 / 4.13 | 0.326 | 0.04 % | 0 |
| ros::Timer | 30 Hz | 15.56 | 0.090 / 0.942 / 4.07 | 0.288 | 0.20 % | - |
| Hypha bare cycle | 30 Hz | 17.80 | 0.521 / 12.01 / 31.75 | 3.214 | 0.37 % | 2 |
| clock_nanosleep abs (2nd) | 30 Hz | 6.16 | 0.067 / 2.50 / 23.92 | 1.489 | 0.11 % | 0 |
| ros::Timer (2nd) | 30 Hz | 8.10 | 0.096 / 2.35 / 28.92 | 1.687 | 0.28 % | - |
| Hypha bare cycle (2nd) | 30 Hz | 5.60 | 0.544 / 15.41 / 36.85 | 3.295 | 0.30 % | 2 |
| Hypha bare cycle under the epoll shim, 20 s | 30 Hz | 11.02 | 0.535 / 2.685 / 8.91 | 0.811 | 0.11 % | 0 |
| clock_nanosleep abs, 20 s | 100 Hz | 13.51 | 0.061 / 3.79 / 32.10 | 1.291 | 0.25 % | 0 |
| Hypha bare cycle, 20 s | 100 Hz | 15.89 | 0.549 / 3.81 / 9.82 | 0.870 | 0.47 % | 3 |
| clock_nanosleep abs, 20 s | 1000 Hz | 17.12 | 0.055 / 2.013 / 58.57 | 0.894 | 0.88 % | 1153 of 20000 skipped (5.8 %) |
| Hypha bare cycle, 20 s | 1000 Hz | 19.61 | 0.512 / 0.990 / 9.32 | 0.541 | 1.35 % | 2174 of 20000 (10.9 %) |

The tails (p99, max, the interval sd of the runs that had one) come from bursts of host disturbance that hit
every program, at different moments: in the second Hypha busy-CPU run 15 of the 17 steps later than 4 ms fall in the window
20.2 to 21.4 s of the run; the `clock_nanosleep` run beside it had 6 such steps and `ros::Timer` 4, spread over the
run. I take the tails as noise and the medians and the shape as the result: with the CPUs awake, `clock_nanosleep` and
`ros::Timer` wake within 0.1 ms at the median (0.055 to 0.096 ms), Hypha's lateness is uniform over [0, 1) ms, median 0.51 to 0.55 ms (`late mod 1 ms` flat at 30, 100 and 1000 Hz,
and the "late" histogram ends at about 1.0 ms: 590 of 602 samples within 1.0 ms at 30 Hz busy, 22 237 of 22 318 at 1000 Hz idle).

### 3.3 The same bare cycle on macOS (`.sdk/`, native, no container)

`build/jitter-mac/bare_cycle` against the installed SDK, `HYPHA_DOMAIN=jitter_mac`; the reference is a sleep to the
absolute grid on a relative `sleep_for` (macOS has no `clock_nanosleep`), same program otherwise.

| program | rate | host load | late median / p99 / max [ms] | interval sd [ms] | interval min / max [ms] | CPU | missed |
|---|---|---|---|---|---|---|---|
| Hypha bare cycle | 30 Hz | 7.37 | 3.75 / 5.38 / 16.35 | 2.609 | 18.88 / 45.89 | 0.07 % | 0 |
| sleep_for to grid | 30 Hz | 9.26 | 3.64 / 8.92 / 45.97 | 3.081 | 16.93 / 78.98 | 0.03 % | 0 |
| Hypha bare cycle | 100 Hz | 6.38 | 1.94 / 3.40 / 14.22 | 1.683 | 0.12 / 72.15 | 0.18 % | 10 |
| sleep_for to grid | 100 Hz | 9.97 | 1.89 / 4.63 / 28.66 | 1.389 | 0.97 / 36.25 | 0.09 % | 0 |
| Hypha bare cycle | 1000 Hz | 6.12 | 0.210 / 0.937 / 4.56 | 0.725 | 0.004 / 19.66 | 1.30 % | 3889 of 30001 (13 %) |
| sleep_for to grid | 1000 Hz | 8.92 | 0.206 / 0.826 / 37.83 | 0.428 | 0.083 / 38.69 | 0.58 % | 0 (2.3 % skipped by the loop) |

Same picture: at 30 and 100 Hz the Hypha cycle is as late as a sleep on the same machine (the lateness is macOS's
timer coalescing there), at 1000 Hz it misses 13 % of the periods.

### 3.4 The EKF of the comparison, re-run today (to see whether the gap is still there)

The paced run of `scripts/compare-ros.sh robot_localization` for each side, as `compare/run_side.sh` runs it
(`compare/jitter/ekf_paced.sh`, results in `build/jitter/ekf/`), interval of the output stamps, ms:

| node | host load | stamp interval sd | receive-time interval sd | min / max |
|---|---|---|---|---|
| ROS 1 EKF | 9.77 | 1.884 | 2.543 | 12.3 / 54.9 |
| Hypha EKF | 7.52 | 2.754 | 2.948 | 21.3 / 46.5 |
| Hypha EKF under the epoll shim | 7.41 | 3.390 | 3.580 | 11.9 / 89.5 |

The recorded run of the comparison (loads 3.1 to 3.9) had 1.2 to 1.3 (report) and, by my recomputation of the same
`output.csv`, 1.57 to 1.78 for ROS 1 and 3.88 to 4.45 for Hypha. The gap today is 1.5 times, not 3 times.

### 3.5 Where the time goes in one wait (epoll shim)

`compare/jitter/epoll_trace.c` (`LD_PRELOAD`) logs the monotonic time at each `epoll_wait` call and return, and the
timeout it asked. Hypha EKF in the comparison (idle VM, with the probe's traffic): 1020 timed-out waits, requested
5 to 34 ms (integers), overshoot over the requested timeout: median 2.16, p90 5.04, p99 8.10, max 36.5 ms. Bare cycle with the CPUs
busy (30 Hz, 602 waits): requested 23 to 34 ms (integers: 0, 25, 26, 30, 31, 33, 34), overshoot median 0.068,
p90 0.075 ms: `epoll_wait` itself is accurate to about 0.07 ms when the CPU is awake. So, with the CPU awake, the whole
0.5 ms median is the rounding up. In an idle VM the overshoot of the wait itself is the 0 to 10 ms (first
traced run: 33 ms asked, 43.1 ms returned; 27 asked, 36.2 returned; 30 asked, 30.5 returned).

## 4. Is the wait the cause? Two causes, one of them not Hypha's

1. In an idle VM every blocking primitive tried (`epoll_wait` in the Hypha run loop, `clock_nanosleep` to an
   absolute time, a `pthread_cond` timed wait in roscpp) wakes 0 to about 10 ms late: the same 4.5 to 4.8 ms interval sd at
   30 Hz in the first runs, 2.5 to 3.1 in the later, at higher load. With the CPUs kept awake the
   two exact primitives drop to median 0.07 to 0.09 ms. I did not look into why the VM wakes late
   (a guest CPU in idle waits for a host timer, which the host coalesces); only that it is not a property of Hypha.
2. What is Hypha's: `epoll.rs:563` rounds every timeout up to a whole millisecond. With the CPU awake this is the
   whole lateness of the Hypha cycle: uniform in [0, 1) ms, median 0.5 ms, sd of the interval about 0.4 ms from it alone
   (the difference of two uniform lateness). At 1000 Hz (period = 1 ms) the step is on average half a period late
   and 11 to 26 % of the periods are missed; at 100 Hz, 0 to 10 of 3000. `next_timed_wait` hands over nanoseconds
   (`dispatch.rs:479-480`) and the rounding happens below it.

Not the cause: the port. A bare cycle with an empty step and no ports has the same jitter as the EKF (4.5 against 3.9 to 4.4 ms
at 30 Hz, same VM, first runs), and the stamp is the step's start (section 1).

## What this does not explain

- Why the ROS 1 EKF in the comparison has an interval sd of 1.2 to 2.5 ms, while a bare `ros::Timer` in the same VM
  has 4.8 (idle) and 3.1 (later, at load). In the ROS node the process also receives 150 messages per second
  (TCPROS sockets, other threads), in the Hypha node the run loop is not woken by them (1 of 1022 waits). My
  guess, not tested: the ROS process's other wake-ups keep the VM's CPU out of idle near the timer's deadline.
  The test that would settle it is a `ros::Timer` node with a 150 Hz subscriber, and a Hypha cycle with a trigger-free
  100 Hz subscription on the same CPU; neither was run.
- The stall (below).

## 5. The stall of 1 s

From the code, nothing in the wait or catch-up logic turns one late wake-up into a second of silence:

- A late wake is one step (section 2): `Cadence::advance` does one division and moves `next` to the first grid point
  after now (`cadence.rs:106-110`), whatever the lateness; `missed` counts the periods, there is no loop over them.
- The only 1 s in the path is `IDLE_BACKSTOP` (`waitset.rs:91`, used at `run.rs:161`): the cap of a wait with no
  deadline. It applies to a cycle only if `next_timed_wait` returns `None` or a value above 1 s
  (`dispatch.rs:476-481`): `None` needs no live host timer, which is a canceled timer
  (`timer_control.rs:107`, called by the application's `Timer::cancel`, not by a cycle) or simulated time. A running
  host cycle has a deadline within one period.
- The numbers of the stall fit one late wake-up per event, not logic: two stalls of 0.92 s and about 1 s are 27.6 and
  30 periods at 30 Hz, and the node counted 55 missed periods; its inputs dropped 14 odometry and 61 IMU samples
  of the 95 + 190 sent in 1.9 s, as the queues of a thread that was not draining them (the probe kept sending); the longest step
  was 22 ms, so the thread was not in a step.
  That is the signature of the thread not running (or blocked before the step) for about a second, which the VM at load 5.7 can do;
  I found no line of Hypha that waits that long. Not reproduced, not tried (as asked). Unproven.

## Proposal

```
[hypha GAP] a rate cycle's host timer waits in whole milliseconds on Linux (epoll_wait timeout rounded up)
hypha today: the run loop turns the next host deadline into a relative Duration in nanoseconds
  (hypha_node/src/waitset/dispatch.rs:463-481) and blocks in iceoryx2's WaitSet, whose Linux reactor calls
  epoll_wait with the timeout rounded up to a whole millisecond (iceoryx2-bb-linux 0.10.1 src/epoll.rs:561-563,
  Cargo.lock). A rate cycle's inputs have no listener, so nothing else ends the wait
  (docs/features.md:75; 1 of 1022 waits of the EKF returned with an event).
Impact: every step starts 0 to 1 ms late, uniformly (median 0.5 ms, against 0.06 ms for clock_nanosleep to an absolute
  time and 0.09 ms for ros::Timer with the CPUs awake). A cycle at 1000 Hz misses 11 to 26 % of its periods
  (7684 of 30002 in 30 s in the container, 3889 of 30001 on macOS, where select() has microseconds, so there the
  cause is the host's timer coalescing); at 100 Hz it is 0.5 ms of a 10 ms period. The docs promise no
  resolution, so this is a gap, not a violation. It is not the cause of the 4 ms jitter of the comparison, which
  every wait primitive has in the idle Docker VM; it is Hypha's own part of it.
Evidence: compare/jitter/ (bare_cycle.cpp, sleep_loop.cpp, ros_timer.cpp, epoll_trace.c, run.sh, analyze.py);
  section 3.2: lateness uniform in [0, 1) ms with an end at about 1.0 ms (590 of 602 within it at 30 Hz busy, 22 237 of
  22 318 at 1000 Hz idle), median 0.51 to 0.55 ms at 30, 100 and 1000 Hz, against 0.055 to 0.067 ms for clock_nanosleep;
  section 3.5: epoll_wait itself returns 0.068 ms after its integer-millisecond timeout.
Proposal: wait for the deadline with a nanosecond timeout: on Linux, epoll_pwait2 (kernel 5.11 and later) in the
  reactor, or a timerfd armed with TIMER_ABSTIME on CLOCK_MONOTONIC attached to the WaitSet for the earliest host
  deadline; or sleep the whole milliseconds in epoll and the last part with clock_nanosleep (absolute) before the
  deadline check. The fix is in iceoryx2's reactor or in how hypha_iceoryx2 uses it. Not tested.
```

```
[hypha DOCS] the timing guarantee of a rate cycle is not stated: the step starts at or after its deadline, late by 0 to 1 ms
  plus the host's wake-up latency
hypha today: docs/execution-model.md:296-313 says "a cycle has no deadline guarantee" and CycleTime::now is the wall
  time at the start of the step, not the schedule; nothing says that the lateness of a wait is rounded to the millisecond,
  that a rate cycle's run sleeps one full wait per period (no wake for inputs), or that the stamp of an output of
  a cycle on host time follows the wake-up, so its interval jitters as the wake-up does.
Impact: a port that stamps with time.now (robot_localization with predict_to_current_time) sends stamps that
  are as irregular as the wake-ups (sd 4 ms at 30 Hz in an idle Docker VM); a consumer that assumes a regular stamp
  interval is wrong. (I did not read how the ROS 1 node stamps.)
Evidence: section 1 (stamp interval sd 4.773 ms against 4.766 ms of the step entry).
Proposal: one sentence in execution-model.md section 6 and cpp-api.md CycleNode: the time of a step is read at its start; the
  scheduled time is not part of CycleTime; a cycle that needs a regular stamp uses the grid (n * period) itself.
```

## Files

- `compare/jitter/bare_cycle.cpp`: the bare rate `CycleNode` (empty step; monotonic entry, `time.now`, missed).
  `rate30.toml`, `rate100.toml`, `rate1000.toml`: its `[cycle] rate_hz`.
- `compare/jitter/sleep_loop.cpp`: `clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME)` loop on a grid (Linux; `sleep_for` elsewhere).
- `compare/jitter/ros_timer.cpp`: roscpp node with one `ros::Timer`.
- `compare/jitter/run.sh <hypha|sleep|ros> <rate> [seconds]`: one container run (`JITTER_SPIN=1`: busy loops;
  `JITTER_PRELOAD=1`: the epoll shim). `compare/jitter/analyze.py <rate> <csv> [--hist]`.
- `compare/jitter/epoll_trace.c`: the `LD_PRELOAD` shim of section 3.5.
- `compare/jitter/ekf_paced.sh`, `ekf_intervals.py`: the EKF re-run of section 3.4.
- Build (in `build/jitter/`, not committed):

  ```
  docker run --rm --name hypha-playground-jitter-build -v hypha-playground-sdk:/sdk:ro -v $PWD:/repo:ro \
    -v $PWD/build/jitter:/work ghcr.io/sdig-vit-petrik/hypha-builder:7e0b6c31bec7-arm64 bash -c \
    "cmake -S /repo/compare/hypha -B /work/bare-build -DPROBE_SOURCE=/repo/compare/jitter/bare_cycle.cpp \
       -DCMAKE_PREFIX_PATH=/sdk/$(cat HYPHA_COMMIT)/prefix -DCMAKE_BUILD_TYPE=Release && cmake --build /work/bare-build \
     && cp /work/bare-build/hypha_probe /work/bare_cycle \
     && g++ -O2 -std=c++17 /repo/compare/jitter/sleep_loop.cpp -o /work/sleep_loop \
     && gcc -O2 -shared -fPIC /repo/compare/jitter/epoll_trace.c -o /work/epoll_trace.so -ldl"
  docker run --rm --name hypha-playground-jitter-build-ros -v $PWD:/repo:ro -v $PWD/build/jitter:/work \
    hypha-playground-ros:robot_localization bash -c "source /opt/ros/noetic/setup.bash && g++ -O2 -std=c++14 \
    /repo/compare/jitter/ros_timer.cpp -o /work/ros_timer -lroscpp -lrosconsole -lroscpp_serialization -lrostime \
    -lxmlrpcpp -lcpp_common -lboost_system -lboost_thread -lpthread -I/opt/ros/noetic/include -L/opt/ros/noetic/lib"
  ```

  macOS: `cmake -S compare/hypha -B build/jitter-mac/bare-build -DPROBE_SOURCE=$PWD/compare/jitter/bare_cycle.cpp
  -DCMAKE_PREFIX_PATH=$PWD/.sdk`, `HYPHA_DOMAIN=jitter_mac ./bare_cycle compare/jitter/rate30.toml`.

## Not run

- A `ros::Timer` at 100 and 1000 Hz (as asked, 30 Hz only); a `ros::Timer` node under traffic, and a Hypha cycle with
  traffic: the test that would show whether activity on the CPU explains the ROS 1 EKF's steadier steps.
- The stall: not reproduced, not tried.
- A tick-level look at the VM's idle wake-up (why it is 0 to 10 ms), or the same measurement on a Linux host.
- Loads below 4 for most runs: the host stayed at 4 to 20; the idle 30 Hz comparison was run twice (loads 3.9 to 5.4 and 12 to 18).
- A fix of any kind.
