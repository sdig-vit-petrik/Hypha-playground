# Hypha playground

Ports of ROS 1 packages to Hypha, a robotics middleware that replaces ROS 1. Each port is a
package under `ports/`, built against an installed Hypha SDK and nothing else from the Hypha
source tree. `reports/` records what Hypha got wrong while porting; `metrics/ports.csv` has
one row per port.

## Layout

| Path | Holds |
|---|---|
| `ports/<port>/` | a port: `src/`, `inc/`, `config/` (TOML), `test/`, `CMakeLists.txt`, `METRICS` |
| `reports/<port>.md` | findings about Hypha, one `[hypha BLOCKER/GAP/DEFECT/DOCS]` entry each |
| `metrics/ports.csv` | one row per port |
| `scripts/` | `install-hypha.sh`, `build.sh`, `in-container.sh`, `measure.sh`, `compare-ros.sh` |
| `compare/<port>/` | what `compare-ros.sh` needs of one port: `port.env`, `params.toml`, input generator, two probes |
| `reports/compare/<port>.md` | the written comparison of a port with its ROS 1 original |
| `HYPHA_COMMIT` | the Hypha commit the ports are built against |
| `.sdk/` | the installed SDK (git-ignored) |

## Install Hypha

```sh
scripts/install-hypha.sh [path/to/Hypha]    # default: ../Hypha
```

The checkout must already be at the commit in `HYPHA_COMMIT`; the script checks out nothing.
It runs the checkout's `install.sh` with prefix `.sdk/`, which builds in `build/install`
inside that checkout, so use a checkout you can write to.

## Build and test a port

```sh
scripts/build.sh hello_cycle      # configure, build and ctest in build/hello_cycle
build/hello_cycle/hello_cycle ports/hello_cycle/config/hello_cycle.toml
```

Ports find the SDK with `find_package(hypha CONFIG REQUIRED)` and `CMAKE_PREFIX_PATH`
(`.sdk/`, or `HYPHA_PREFIX`). Transport tests need `/tmp/iceoryx2` writable; for a stale
shared-memory error run `.sdk/bin/hypha clean`.

## Build and test a port in the builder container

For a port whose third-party code does not build on macOS (`hesai_lidar`):

```sh
scripts/in-container.sh hesai_lidar                              # builds the SDK once, then the port, runs ctest
scripts/in-container.sh hesai_lidar bash /repo/ports/hesai_lidar/test/performance.sh   # and runs a command
```

It builds the SDK of `HYPHA_COMMIT` into the volume `hypha-playground-sdk` (`/sdk/<commit>/`, cached
by a `done` marker; the same one `compare-ros.sh` uses), builds the port there with
`compare/hypha/build-port.sh`, and runs the command in the builder container with a 2 GB `/dev/shm`
and a writable `/tmp/iceoryx2`. In the command, `$SDK`, `$PORT_BUILD` and `/work`
(`build/in-container/<port>`) name the SDK, the port's build directory and a writable place.

## Measure a port

```sh
scripts/measure.sh hello_cycle            # print the row
scripts/measure.sh hello_cycle --write    # put it in metrics/ports.csv
```

Finding counts come from `reports/<port>.md`; other numbers come from `ports/<port>/METRICS`
(`KEY=VALUE` lines). A missing key leaves its column empty.

## Compare with ROS 1

```sh
scripts/compare-ros.sh imu_filter_madgwick    # writes reports/compare/imu_filter_madgwick.md
scripts/compare-ros.sh twist_mux              # writes reports/compare/twist_mux.md
scripts/compare-ros.sh robot_localization     # writes reports/compare/robot_localization.md
```

Runs the released ROS 1 Noetic node and the ported Hypha node under the same synthetic input
(one CSV from a seed, replayed by a probe on each side), one after the other,
each in a Docker container on the same CPUs, and reports whether their outputs agree and how
they perform: output rate, input-to-output time, CPU share and resident memory of the node
process, samples lost. The report states the method's limits and marks the numbers
"preliminary" when the host's load average is 4 or more at the start of a run.

It needs Docker, the Hypha checkout (`HYPHA_CHECKOUT`, default `../Hypha`, only read) at the
commit of `HYPHA_COMMIT`, and that commit's builder image (`docker/build.sh builder` there).
`COMPARE_NODE_CPUS` (default `2,3`) and `COMPARE_PROBE_CPUS` (default `4,5`) pick the Docker
VM CPUs. The script keeps these between runs:

| Name | Holds |
|---|---|
| image `hypha-playground-ros:<port>` | `ros:noetic` with the `ros-noetic-<package>` binary of the port |
| volume `hypha-playground-sdk` | per Hypha commit: the SDK built from `git archive` (out of tree), the port built against it by `scripts/build.sh`, the probe, and Cargo's crate cache |
| `build/compare/<port>/` | the input, and each side's raw output, CPU samples and logs |

Containers run with `--rm`. The first run builds the SDK (tens of minutes); later runs rebuild
only what changed. To add a port, write `compare/<port>/`:

- `port.env`: the ROS package and node, the Hypha executable and TOML, the input, and
  optionally `PHASES` (default `paced full`; `paced-repeat` is the paced run again; any other
  name replays the paced input, and one that starts with `lockstep` runs on simulated time:
  the container has `SIM_TIME=1`, `/use_sim_time` is set on the ROS master, the Hypha node has
  `HYPHA_USE_SIM_TIME=1`, and the probe drives the clock).
- `params.toml`: each ROS parameter beside the TOML key it matches; the script refuses a row
  that disagrees with the TOML (a row with no `toml_value` says the key is absent). A list of
  structs is written `list[element].field`. A node that takes a list is started by
  `compare/ros/params-node.sh`, which sets the parameters with `rosparam` first.
- `generate_input.py`, `ros_probe.py`, `hypha_probe.cpp`: the input and the two probes. They
  know the port's message types; the rest is shared.
- `report.py` (optional): the port's own report, in place of `compare/report.py`, which compares
  samples by stamp. `compare/twist_mux/` compares forwarded messages by value.
- `notes.md` (optional): text the report appends.

## Rules for a port

- Consume Hypha only through the installed SDK. No path into the Hypha source tree appears
  in a port, `scripts/build.sh` or `scripts/measure.sh`.
- Topics and parameters come from the TOML file; code fixes no topic name.
- A Hypha problem is written up in the port's report, not worked around in the node.
