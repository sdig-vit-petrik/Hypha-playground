# perf: what Hypha costs in a system

How to measure the CPU, the instructions, the heap allocations and the copies that Hypha adds to the nodes of
`systems/arm6dof`, `systems/nav2d` and `systems/autoware`, outside the lockstep, and how to tell whether a change of Hypha
or of a port made them cheaper. `compare/` sets one node against its ROS original; this measures what part of each node's
work is the framework's.

It was first done for Hypha #357 (2026-11-29, Hypha `779167ad`, macOS on an M1 Pro). The numbers and findings of that run
are in #357 and in Hypha #453 to #464: they are the baseline to compare a new run with. The scripts are macOS only; the
measurement on aarch64 Linux, Hypha's target, is still to do (Hypha #460, below).

| Question | Script | Result |
|---|---|---|
| How much does each node use? | `run.sh` | instructions retired and CPU per process, from the process's own counters |
| Did a change make it cheaper? | `ab.sh` | interleaved runs of two builds, the change per node |
| Where does the CPU go: Hypha, its SDK headers, the application? Which mechanism of the loop? | `profile.sh` | `attribution.txt`, `phases.txt` |
| Who calls a function, a system call, a copy? | `callers.py` | the Hypha call chains above it |
| Which heap allocations are made in steady state, and where? | `allocations.sh` | allocations per second by owner and call site |

## 1. Prepare a measurement checkout

Measure in a checkout of its own. The plants get a patch that is never committed, and the build directory, the SDK and the
results stay apart from the everyday ones.

```sh
git worktree add ../pg-perf origin/main && cd ../pg-perf
scripts/fetch-vendor.sh                       # or link .upstream of the main checkout: the UR5e model is in it
git apply perf/plants-host-time.patch          # SIM_HOST_TIME=1 runs a plant on host time, without /clock

# the SDK at HYPHA_COMMIT, as install.sh builds it but with its symbols (fat LTO stays: the code is the shipped code)
git -C ../Hypha worktree add --detach ../hypha-perf "$(cat HYPHA_COMMIT)"
CARGO_PROFILE_RELEASE_STRIP=false CARGO_PROFILE_RELEASE_DEBUG=line-tables-only bash ../hypha-perf/install.sh "$PWD/.sdk"

# the ports of a system, optimized and with symbols: the ones its launch.sh puts on PATH, and the system's own apps
system=arm6dof
ports=$(sed -n 's/^for port in \(.*\); do$/\1/p' systems/$system/launch/launch.sh)
[ -f systems/$system/CMakeLists.txt ] && ports="$ports $system"   # nav2d and autoware have apps of their own
for port in $ports; do CFLAGS=-g CXXFLAGS=-g scripts/build.sh "$port"; done
```

`map_server` does not build on macOS (no SDL_image 1.2): its build fails and `run.sh` starts `nav2d_map` in its place, as
`systems/nav2d/launch/launch.sh` does. In this checkout `.sdk` and `build/` are the profiling ones, so the scripts need no
variables. Elsewhere, `HYPHA_PREFIX` names the SDK and `BUILD` the build directory.

Autoware needs a recording longer than the measurement: the bag1 route of the Isuzu data, 36.5 s of lidar
(`../Hypha/data/isuzu/all-sensors-bag1/isuzu-localization-bag1.mcap`, or `ISUZU_INPUT`). The slice in `fixtures/` and the
bag4 route are 18 s or less. A `--loop` restarts every node at each lap (exit 75), so a profile would see the starts.

A quiet machine helps profiles, not counts. Instructions retired move by ±2% between identical runs whatever else runs. CPU
time moves by 30%: a thread can run on an efficiency or a performance core. Before a run, check `ps` for other systems:
another session's Autoware on the same machine is common. Each system here runs in a bus domain of its own (`perf_<system>`),
so it does not mix with them.

## 2. Outside the lockstep

The lockstep costs work of its own (acknowledgements on `/clock_progress`, the barrier, the upstream hold), and a vehicle
runs on host time, without it. So the systems run without it:

- `arm6dof` and `nav2d` run on host time. The plant steps as a rate cycle (`SIM_HOST_TIME=1`, the patch) and every other node
  follows the host clock, as on a robot. (Since Hypha #453 a clock driver also runs open loop, but its nodes then follow
  `/clock`: simulated time, not the robot's.)
- `autoware` is an open-loop playback (`HYPHA_ENABLE_LOCKSTEP` unset or 0, `replay-flow-control.md` §4.6): the player paces by
  `--rate 1` and the nodes follow `/clock` without reporting progress. They are on simulated time, so every input is copied
  into the cycle's history, which host time would read in place (Hypha #459). A copy seen there is not one of the vehicle.

`run.sh` starts the nodes itself, not through `hypha launch`. macOS drops every `DYLD_*` variable when it starts a protected
binary (`/bin/sh`, `/usr/bin/env`), and a launch unit is `/bin/sh -c`. The interposer and a second SDK would then never
reach the node. `run.sh` exports them inside each node's own subshell (`WRAP_ENV`). Its node lists follow the launch files,
and it names a unit of the launch file that it does not start.

## 3. The measurements

All results go to the directory given; under `build/` they stay out of git.

**Totals.** `perf/run.sh <system> <seconds> <out> [warm-up]` writes `warm.txt` and `end.txt`: for each node its
instructions, cycles, user and system time (`proc_pid_rusage`), after the warm-up and at the end. The difference over the
time between them is the node's rate. These are the numbers to quote; a profile only says how they divide.

**A/B.** `perf/ab.sh <system> <runs> <out>` runs side A and side B in turn (`A B A B …`, three of each is enough) and reports
each node's mean instructions per second, its spread and the change. A side is a set of variables:

```sh
# another libhypha_ffi, the ports unchanged: same library version (libhypha_ffi.NN), check with DYLD_PRINT_LIBRARIES=1
B_ENV="WRAP_ENV=DYLD_LIBRARY_PATH=$PWD/../sdk-b/lib" perf/ab.sh nav2d 3 build/perf/ab-probe
# other ports: a build directory of links can take a few ports from another build
B_ENV="BUILD=$PWD/build-b" perf/ab.sh autoware 3 build/perf/ab-lidar
```

The second SDK is built like the first, from a Hypha worktree with the change, into its own prefix. Example from #357: the
housekeeping probe off (#454) took nav2d from 361 to 203 M instructions per second, −43.8%.

**Where the CPU goes.** `perf/profile.sh <system> <out> [seconds] [warm-up]` records an Instruments Time Profiler trace of
all processes while the system runs (`xctrace`, from Xcode), then:

- `attribution.txt`: each node's samples by owner. `hypha-rs` is `libhypha_ffi`: the Rust runtime, its std and iceoryx2.
  `hypha-cxx` is the SDK's headers compiled into the node (capture, stage, the codecs). `app` is the rest of the node's
  binary, `lib` another library (PCL, MuJoCo, KDL). Then the top functions, and the system calls under Hypha's frames.
- `phases.txt`: the samples by mechanism. The buckets are the wait (`select`), the listener drain (`recvfrom`), the publish
  wake-up (`sendto`), the loan, the send, the input drain, the housekeeping probe, the service poll, the upstream hold,
  node state, logging, the rest of Hypha's dispatch, the SDK headers, and the application. The patterns are function names
  of Hypha `779167ad` and iceoryx2 0.10.1 (`phases.py`): check them after a refactoring.
- `stacks.jsonl`: every sample's stack, for `callers.py`.
- `profile.trace`: open it in Instruments for a call tree.

`perf/callers.py <stacks.jsonl> <regex>` gives the share of samples under a matching frame and the Hypha frames above it. It
answers "why does a node open files in steady state" (`'open_existing|read_dir'`), "who formats strings" (`'fmt::write'`),
or "who parses TOML" (`'toml::de'`).

**Allocations.** `perf/allocations.sh <system> <out> [seconds] [warm-up]` runs the system with `alloccount.c` in every node.
It is a `DYLD_INSERT_LIBRARIES` interposer that counts each allocation by its call stack, so slower: take rates from it,
never CPU. `allocations.txt` gives each node's allocations per second between two snapshots after the warm-up, by owner and
by call site (symbolized with `atos`). A per-step allocation shows as a rate equal to the steps per second (about 760/s in
the 1 kHz loop under the interposer).

**Copies.** `callers.py` on the stacks with `'memmove|memcpy|bzero|memset'` names each copy and its caller. `__bzero`
under `Iox2Publisher::loan` is the zero fill of a loan (#463). `CycleHistory::push_from` is an input copied into the history
(on simulated time, or under 64 KiB). `Output<M>::stage` is a message serialized by `send()`. A copy inside
`NodeStep::operator()` is in the step's own code.

## 4. Traps

- **The profiler locks in phase with a 1 kHz loop.** The Time Profiler samples each core at about 1 kHz; a node that wakes
  every millisecond can be found running at nearly every sample, and its samples then exceed its CPU three to eight times
  (two of five runs in #357). `attribute.py` compares each node's samples with its own count and flags it. Normally the
  samples cover 50–90% of the CPU (system call time is undercounted). Take shares from an unflagged run and totals from the
  counters.
- **samply charges a sample's CPU to the stack where the thread is at that moment.** In an idle-heavy loop that is the
  `select` it went back to, so the step's work disappears into the wait. Do not use samply's CPU weights for shares.
- **CPU time is not comparable across runs** (efficiency and performance cores): A/B on instructions.
- **macOS strips `DYLD_*`** at every protected binary (`/bin/sh`, `/usr/bin/env`). Set them through `WRAP_ENV`: one exported
  in the shell before a script does not reach the nodes.
- **A patched node must still read its parameters.** A plant that skips the clock driver but leaves `[clock]` keys unread is
  refused at start (unread parameters, exit 78): the patch returns after the keys are read.
- **The wait and the wake-ups are macOS's.** `select` and unix datagram sockets cost differently from Linux `epoll` and
  `timerfd`. Mechanisms that are the same on both (the probe, polling, allocations, copies) carry over; the shares of the wait
  and the wake-ups do not. Timer resolution and the jitter of a 1 kHz loop are out of scope: iceoryx2's timers have 1 ms
  resolution.
- **An interposed process allocates more slowly and steps less often** (760 instead of 1000 steps a second in arm6dof): its
  rates are per step of that run.

## 5. On aarch64 Linux (to do, Hypha #460)

Not done yet. The scripts here read macOS counters (`libproc`) and interpose with `dyld`. On Linux the same measurement is:

- the builder image of the pin (`scripts/in-container.sh`) with `perf` installed;
- `perf stat -e instructions,cycles -p <pid>` for the totals;
- `perf record -g` and `perf script` for the stacks, which `attribute.py` would need a reader for. Build the SDK with
  `RUSTFLAGS=-Cforce-frame-pointers=yes` and the ports with `-fno-omit-frame-pointer`, or record with `--call-graph dwarf`;
- `LD_PRELOAD` of a Linux build of `alloccount.c`, or `heaptrack`, for the allocations.

Note what differs from macOS: the wait (`epoll_wait`), the deadline timer (`timerfd_settime` per turn) and the wake-up
(`sendto` on a unix datagram socket).

## 6. What to do with the results

Findings about Hypha go to issues in the Hypha repository, one per mechanism, with the measurement and a "Done when". The
"How it was measured" block of Hypha #453 to #461 is a model. Findings about a port go to an issue here. A report, a table
of numbers or a profile is not committed (`AGENTS.md`): quote the numbers in the issue or the pull request, against the
baseline of Hypha #357.

## Files

| File | What it is |
|---|---|
| `run.sh` | Starts a system outside the lockstep and writes each node's counters after the warm-up and at the end |
| `ab.sh`, `ab_report.py` | Interleaved runs of two sides and the change per node |
| `profile.sh`, `attribute.py`, `phases.py`, `callers.py` | The Time Profiler trace and its reading: by owner, by mechanism, by caller |
| `allocations.sh`, `alloccount.c`, `alloc_report.py` | The allocation counter and its report |
| `tool.sh`, `rusage.c` | Builds the two C helpers into `<build>/perf-bin`; `rusage` reads a process's instructions, cycles and time |
| `plants-host-time.patch` | Lets `ur5e_sim` and `nav2d_sim` run on host time, without driving `/clock`, so that every node runs as on a robot; never commit it applied |
