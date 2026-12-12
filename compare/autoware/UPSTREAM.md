# Upstream: the ROS 2 side of the Autoware comparison (`compare/autoware/ros2/`)

The image `hypha-playground-ros2-autoware:<hash>` (built by `compare/autoware/build-ros2.sh`) holds the original Autoware nodes of the
packages the ports under `ports/autoware_*` are taken from, built for ROS 2 Humble (arm64) from the same upstream commits, and two adapters.
Nothing of Autoware is edited, patched or copied into the tree: `autoware.repos` names every source by its commit and `vcs import --shallow` fetches it.

## Sources (`ros2/autoware.repos`)

| Repository | Commit | Where the ports have it |
|---|---|---|
| `autoware_core` (tag 1.10.0) | `384bcd47e6d2fd21e5954a915153aa5303b34a53` | `ports/autoware_{crop_box_filter,ground_filter,map_projection_loader,gnss_poser,gyro_odometer,ekf_localizer}/UPSTREAM.md` |
| `autoware_universe` (tag 0.53.2) | `62a5739d4d5a34f27f6aa15702c8ff59fa4d862c` | `ports/autoware_{euclidean_cluster,shape_estimation,detected_object_feature_remover,multi_object_tracker}/UPSTREAM.md` |
| `applanix` (`main`) | `6689c1ba2796b2c6cc77a6e9c5dd1c1507d8f862` | `ports/applanix_driver/UPSTREAM.md` |
| `autoware_utils` | `9cb6f102ab4fce01a1ba1b847c9a57e822184268` | `scripts/fetch-vendor.sh` |
| `autoware_msgs` | `bb8e7bf5d97168663e0e7b357929e4fcdbd3a967` | `scripts/fetch-vendor.sh` |
| `autoware_internal_msgs` | `4144effa727d194554ad78d343683201bbbbc427` | `scripts/fetch-vendor.sh` |
| `autoware_lanelet2_extension` | `b1df9ed04d361562b08b1a0ac33451c2031b8f8c` | `scripts/fetch-vendor.sh` |
| `tier4_autoware_msgs` (`1.0.0-alpha`) | `ed0b9e86ff72598178c9030ec1b52515ef98d69a` | `ports/autoware_euclidean_cluster/UPSTREAM.md` |
| `muSSP` | `c79e98fd5e658f4f90c06d93472faa977bc873b9` | `ports/autoware_multi_object_tracker/UPSTREAM.md` (the version `build_depends_stable.repos` of `autoware_universe` pins) |
| `autoware_cuda` (tag 1.0.0) | `ee709ac98b4e5d6105288d7ace9062281d52dfb7` | not in the ports: `autoware_shape_estimation` lists its packages as dependencies; the version of `build_depends_stable.repos` |
| `autoware_cmake` (tag 1.4.0) | `7796130d9fe9e45d8ec5e24815db9364dc4300f0` (lightweight tag, `git ls-remote`) | not named by a port (CMake macros only); the last tag before the `autoware_core` commit (2026-09-30) |
| `autoware_adapi_msgs` (tag 1.9.2) | `35a7aeb97dfbbbc363c49fc032ded0c8ba172e24` (lightweight tag, `git ls-remote`) | not named by a port (the interface of `autoware_component_interface_specs`, which `autoware_map_projection_loader` builds against) |

Not from the sources: Humble's own packages (`rosdep`: PCL, Lanelet2, GeographicLib, `diagnostic_updater`, `geographic_msgs`, `unique_identifier_msgs`,
`tensorrt_cmake_module`, ...), as the build of the packages needs them; the ports carry the equivalents of those (`third_party/`, `ports/unique_identifier_msgs`).
`rosdep install` runs for the closure of the ten packages only (`colcon list --packages-up-to`), 58 packages of the workspace.

Build: `colcon build --packages-up-to <the ten packages and applanix_msgs> --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF`, bounded by
`MAKEFLAGS=-j4` and `--parallel-workers 2`. The tests of the packages are not built (`BUILD_TESTING=OFF`). `autoware_shape_estimation` builds without CUDA and
TensorRT (its CMake leaves `tensorrt_shape_estimator` out), as in `autoware_universe`'s CPU-only build; the ports do the same.
The RMW of the image is `rmw_cyclonedds_cpp` (`RMW_IMPLEMENTATION`).

One edit of the workspace, not of a file of upstream: the `applanix` repository carries its own copy of the package `autoware_sensing_msgs`, which the
workspace has from `autoware_msgs` too (the same files, per `ports/applanix_driver/UPSTREAM.md`); colcon refuses two packages of one name, so the Dockerfile
puts a `COLCON_IGNORE` into the applanix copy.

## The adapters (`ros2/src/compare_adapters/`)

The two nodes of the stack that are not Autoware's. Neither is a port of an upstream node; each is the ROS 2 form of what the Hypha side runs.

### `lvx_replay_node` (component `compare_adapters::LvxReplayNode`, node name `lvx_client`)

The lvx_client of the Applanix driver on the GSOF records of a bag: what `ports/applanix_driver/src/lvx_client_replay_node.cpp` does on Hypha, in rclcpp.
It subscribes to the records as the driver published them (`/lvx_client/gsof/ins_solution_49`, `.../ins_solution_rms_50`, `applanix_msgs`) and runs, for each
GSOF 49, the callbacks upstream's `LvxClientRos` registers for it, in their order (save; fix, odometry, IMU; the record again; the orientation of Autoware; the
twist), with upstream's conversions. Its parameters are upstream's names with the defaults of `systems/autoware/config/lvx_client.toml`:
`child_frame` `gnss_ins_link`, `publish_gsof_msgs` false, `publish_tf` false, `time_source` `now`, the topics `/applanix/lvx_client/gnss/fix`,
`/applanix/lvx_client/autoware_orientation`, `/applanix/lvx_client/twist_with_covariance`. The odometry and the IMU message are computed and not published, as the
Hypha config turns those outputs off with an empty topic (`odom_topic`, `imu_topic`, `gsof_49_topic`, ... are parameters, empty means off). The services
`/lvx_client/set_origin` and `/lvx_client/reset_origin` are upstream's.

Compiled from, with no copy of the sources in the tree:

| Source | From | SHA-256 (informational) |
|---|---|---|
| `applanix_driver/{include,src}`: the GSOF types and parsers, `status.cpp`, `conversions.cpp` | the `applanix` repository of the workspace (commit above) | those of `ports/applanix_driver/` are the same bytes (checked with `cmp`), but `include/applanix_driver/utils/byteswap.h` (the macOS edit of the port) |
| `gsof_from_ros.hpp` | `ports/applanix_driver/src/`, staged into the build context by `build-ros2.sh` (the hashes are informational: they track the port and change with it) | `f5fa5c16d8f3eda9a2ed873963753f38f37bc2c71e333bff442256a6b6b22691` |
| `gsof_from_ros.cpp` | the same | `87f88e137f2d8698342ece8d23c4b62953e944d7f7f424fd9f6d8f3077c9bb01` |

The SHA-256 column is informational: the staged files are the port's, and their hashes change when the port does. Nothing checks them; the build uses whatever `build-ros2.sh` stages.

Differences from the Hypha node that the framework makes: `time_source = now` is the clock of the node (`use_sim_time` makes it the clock of the bag), the
inputs have the QoS `QoS(100).reliable()` (`keep_last(100)` per topic: the last 100 records are kept, which is enough for the bag's rates, and not a guarantee that none is lost) and the outputs depth 10 (upstream's `advertise`). A reliable subscription needs the bag player to offer reliable QoS for the GSOF topics (rosbag2's player offers the recorded QoS, normally reliable); Task 2 checks it. `std::optional<GeographicLib::UTMUPS> utm_` is upstream's
member, never set and dereferenced for `toOdometry`, as upstream's and the port's (their bug, `ports/applanix_driver/UPSTREAM.md`).

### `isuzu_initializer_node` (component `compare_adapters::IsuzuInitializerNode`, node name `isuzu_initializer`)

`systems/autoware/app` in rclcpp: the first pose of the GNSS poser (`/sensing/gnss/pose_with_covariance`) is sent once as the `/initialpose` of the EKF; the EKF is
then activated through its `trigger_node_srv` service (`/localization/pose_twist_fusion_filter/trigger_node_srv`, `std_srvs/SetBool`), as Autoware's pose
initializer does. A call that fails, or has no reply within 1 s, is made again at the next pose; one call is in flight at a time. The topics and the
service are those of `systems/autoware/config/isuzu_initializer.toml`.

One difference from the Hypha side, written down because it changes behaviour: the ROS 2 node skips poses whose x, y or yaw variance is 0. Until the
bag's first GSOF 50 (accuracy, 5 Hz) the driver's orientation carries no RMS, so the poser publishes a yaw variance of 0. In ROS 2 the map projection
info is latched before the drive starts, so the poser publishes from the first GSOF 49, and an initial pose taken then leaves the EKF's innovation
covariance singular ("LLT decomposition failed"); in some runs its state turned NaN and the tracker published nothing (#117). On Hypha the poser
publishes only once the map projection info has arrived, about 0.3 s into the drive and after the first GSOF 50, so its first pose always has the
covariance and the rule never applies there.

Differences from the Hypha node that the framework makes: the request and reply topics of Hypha are a real service here; a sample published before the EKF's
subscription is discovered is lost in DDS (not on Hypha's topics), so `wait_for_subscriber` (default true) holds the first pose until `/initialpose` has a
subscriber, and a call is held until the service is discovered (`service_is_ready`); both only delay.

## The ROS 2 launch (`ros2/launch/stack.launch.py`) and the parameters (`params.py`)

| Source | Commit | Used for |
|---|---|---|
| `autoware_launch` (tag 0.53.1, a lightweight tag) | `5214c4e855dc4ba6b58f0ccd3ae318a5a0f44c4d` | the grouping of the composable layout (not built, not copied: read at the commit, nothing of it is in the image) |

`autoware_launch` has no release of the number of `autoware_universe` 0.53.2 (its tags 0.53.0 and 0.53.1 are of 2026-11-27, after 0.53.2 of
2026-11-01); 0.53.1 is the last of the 0.53 series. At that commit `autoware_launch/launch/autoware.launch.xml` starts one
`pointcloud_container` (`pointcloud_container.launch.py`, `use_multithread: true`, so `rclcpp_components`' `component_container_mt`), and loads into it:

- the crop box and the ground filter, `autoware_universe_launch/autoware_perception_launch/launch/obstacle_segmentation/ground_segmentation_rule_based.launch.xml`
  (with `use_intra_process_comms` true; the nodes there are `autoware_pointcloud_preprocessor`'s crop box and `autoware_ground_segmentation`'s scan ground
  filter, the stack here has the `autoware_core` ones that the ports are taken from);
- the voxel grid based euclidean cluster, `autoware_euclidean_cluster`'s `voxel_grid_based_euclidean_cluster.launch.py` through `LoadComposableNodes` into the same
  container, **without** the intra-process flag.

The shape estimation, the feature remover (`detected_object_feature_remover.launch.xml`), the multi object tracker and all of localization are plain nodes there.

**The composable layout of the comparison extends that grouping** (decided by the coordinator: the strongest ROS 2 configuration, the spec's "the perception nodes in one
container"): `layout:=composable` loads all six perception nodes (crop box, ground filter, voxel cluster, shape estimation, feature remover, tracker) into one
`component_container_mt` with `use_intra_process_comms: true` on every one. A component that refused intra-process would stay in the container with it off and be named in
`ros2/launch/topics.py` (`NO_INTRA_PROCESS`); none does (see the fix report). Localization (map projection loader, the two adapters, gnss poser, gyro odometer, EKF) stays
separate processes in both layouts, as autoware_launch has it (its `map` component starts the loader as a node). `layout:=multiprocess` has twelve processes.

The parameters of a node come from upstream's own files first (their packages' `config/`, in the image) so that what the port does not have stays at upstream's
default, then from the translation of the TOML (`params.py`), then `use_sim_time: true`. The namespaces are autoware_launch's where upstream's relative debug topics
then land on the names of the TOML files. Nothing of upstream is edited.

Differences from the Hypha side that the framework makes (the table is `params.py --table`):

- `max_queue_size` of the crop box and the ground filter is upstream's own parameter (default 5): the value of the TOML (3, the depth of Hypha's cloud policy) is given
  to ROS 2 too. For the other nodes it is Hypha's (the policy of the service); rclcpp has the depths of upstream's QoS.
- `tf_topic = ""` (no dynamic transform read) has no equivalent: a tf2 listener of rclcpp always subscribes to `/tf`.
- The EKF's odometry is `/localization/kinematic_state` here (the name of the plan and of autoware_launch's output after the stop filter); the TOML of the Hypha
  EKF names it `/localization/pose_twist_fusion_filter/kinematic_state` and the Hypha side of the comparison names it as this one does.
- `cyclonedds.xml` is the file of the Autoware documentation ("DDS settings for ROS 2 and Autoware") with `multicast="true"` on the loopback interface: a container's `lo` has no
  MULTICAST flag, `default` turns multicast off, and a participant index of `none` then cannot discover (the 10th process fails to create its node).

## The input bag (`ros2/xyzirc_bag.py`)

**ROS 2 plays the rewritten bag, not the raw `all-sensors-bag1.db3`**, because the ground filter would refuse the raw cloud, and because the Hypha side's recording has the same
rewrite: both sides then read the same points. Player: `ros2 bag play <rewritten bag> --clock 100 -r 1 --topics ...` (/clock at 100 Hz, as on the Hypha side with 10 ms chunks).

The recording holds the concatenated cloud as XYZI (four `float32`); `autoware_core` 1.10.0's ground filter reads only XYZIRC and refuses an XYZI cloud. The Hypha side plays
`isuzu-localization-bag1.mcap`, which `hypha convert --xyzirc` made from the same recording (`apps/hypha_tools/src/point_layout.rs`: intensity rounded and held to 0..255 as
`uint8`, `return_type` and `channel` 0, `row_step` = width x 16). `xyzirc_bag.py` makes the same rewrite on the rosbag2 bag, offline, and writes the five topics of the comparison
(types, offered QoS and times of the original), so the ROS 2 stack reads the same points and does no conversion in a measured process. This recording's intensities are all
below 0.5 (the highest is 4.6e-41), so they all become 0, on both sides. It is a rewrite of the input, not an edit of upstream.

## The Hypha side (`hypha/`)

The reduced stack of the comparison is the twelve nodes of `systems/autoware`, open loop, each started directly, without the occupancy grid map and the camera chain.
`hypha/nodes.txt` lists them (`<name> <executable> <config path>`); the names are those of the TOML files and of the ROS 2 nodes. The configs are the files of
`systems/autoware/config`, referenced in place, except two copies in `hypha/` where the wiring of the comparison differs. A key of those copies is the system's, but the one topic:

| File | Topic | The system's | The comparison's |
|---|---|---|---|
| `shape_estimation.toml` | `ports.inputs.input` | `.../clustering/camera_lidar_fusion/clusters` | `.../clustering/objects_with_feature` (the fusion is not in the stack) |
| `ekf_localizer.toml` | `ports.outputs.ekf_odom` | `/localization/pose_twist_fusion_filter/kinematic_state` | `/localization/kinematic_state` (the name the ROS 2 side has) |

No consumer of the EKF's odometry is in the reduced stack. `test_params.py` compares the topics of these files with those of `ros2/launch/topics.py` and checks that the copies
differ from the system's in no other value.

`hypha/run.sh` builds the SDK of `HYPHA_COMMIT` (`sdk.sh`, into the volume `hypha-playground-sdk`), the twelve executables in Release (`build.sh`: what
`compare/hypha/build-port.sh` stages and configures, but only the target of each node, not the tests of the ports) and starts `hypha/smoke.sh` in the builder container:
the nodes with `HYPHA_USE_SIM_TIME=1 HYPHA_OPEN_LOOP=1` in `systems/autoware`, then `hypha play --clock --chunk 10 --rate 1` (`/clock` at 100 Hz, as on the ROS 2 side)
of the five topics of `isuzu-localization-bag1.mcap` (perf/run.sh's flags otherwise), and the rates of the tracking objects and of `kinematic_state` by `hypha topic hz`.

## The measurement (`sample.py`, `run_stack.sh`, `scripts/compare-autoware.sh`)

`scripts/compare-autoware.sh [runs]` runs hypha, composable and multiprocess, interleaved, each in a fresh container (`--cpuset-cpus 2-9`, `--memory 6g`, no swap, no CPU
quota, `--shm-size 2g`, a tmpfs at `/tmp/iceoryx2`, on every side; the ROS 2 containers also set the three sysctl of the Cyclone settings) and `compare/autoware/run_stack.sh`
inside it: the stack on CPUs 2-7, and the player, the recorder of the two outputs and the sampler on 8-9 (`taskset`). Ready is every node in the graph (`hypha node list`,
the ROS 2 graph through `ros2/ready.py`) and each output topic advertised and subscribed (by the recorder), or 20 s; then `SETTLE_S` (5) more seconds on both sides, because a
ROS 2 sample sent before DDS matched its reader is lost (a run that started the player 2 s after ready had its first GNSS pose without orientation and the tracker never got a
transform); the window is from the start of the player to its exit. `sample.py` (once a second, plus snapshots at ready, at the start, at the end of the window and at the tail) reads the same
fields on both sides: per process, summed over its threads, the context switches, threads, CPU ticks, RSS, and PSS/USS from `smaps_rollup` (shared memory, Hypha's iceoryx2
in `/dev/shm`, is in PSS); per container, `cpu.stat`, `memory.current`/`peak`, `memory.stat` anon/file/shmem and the kernel keys (`sock`, `kernel`, `slab`, `kernel_stack`), the load,
the `steal` column of the first `cpu` line of `/proc/stat` and the `/dev/shm` use, and the socket counters of `/proc/net/sockstat` and `sockstat6`. `shm-end.txt` and `cgroup-*.txt`
keep the raw `df`/`du` and cgroup files. The roles of `pids.txt` are node, launcher (ROS 2: `ros2 launch`), helper (a `ros2 daemon`, if one runs: none does), player,
recorder and sampler; the composable container is `perception_container` with the six nodes it hosts in the last column. The ROS 2 recorder writes sqlite3 (`outputs/`):
the image has no mcap storage plugin; Hypha's is `outputs.mcap`. `python3 -m unittest compare/autoware/test_sample.py` tests the sampler against a fake `/proc`.

Reading the numbers (what the container runtime and the cgroup make of them):
- The runtime is OrbStack (Docker 29.8.2, runc, a Linux 7.2.12-orbstack VM; not Docker Desktop); `meta.env` of a series names it and the kernel. That kernel has no PSI, so
  `cpu_pressure` of `sample.py` is `null` there.
- cgroup v2 charges a page-cache page to the cgroup that touched it first: the bag that the player reads, and the binaries, would be charged to whichever run read them first.
  `compare-autoware.sh` drops the page cache of the VM before every run (`drop_caches.txt` in the run's directory, by an alpine container pinned by digest). The memory figure to read
  is the PSS sum of the nodes; the container's anon + shmem is context (it also holds the launcher and the recorder); `file` and `memory.peak` (which includes file cache) are context
  too. The mcap of Hypha and the (larger) bag of ROS 2 are still read by the player in the container, so `file` differs by side by construction, and the VM reclaims cache on its own
  (the `file` figure at the end of the window and after the tail of one run can differ by hundreds of MB).
- This VM charges no kernel memory to the cgroup (`sock`, `kernel` and `slab` of `memory.stat` are 0), so the kernel socket buffers of ROS 2's DDS (UDP) and the kernel stacks of its
  threads are in neither anon + shmem nor PSS. `sample.py` therefore also reads `/proc/net/sockstat`: its TCP and UDP `mem` counters are the kernel's protocol-wide ones (a buffer
  filled in one container shows in the `mem` of another), so `compare-autoware.sh` reads `/proc/net/sockstat` in a fresh container just before each run's container starts
  (`sockstat_baseline.txt`) and the report gives the peak and mean over the window samples of the counter minus that baseline (nothing clamped; sampling at 1 Hz can miss short peaks); the socket counts and the fragment memory are those of the container's
  own network namespace. The report states the zero charge from the data of each series, not from this text.
- `steal` is read from `/proc/stat` (the VM's). A hypervisor that does not report it shows 0, which the report says in those words.
- The container totals (`cpu.stat`, `memory.stat`) include the launcher, the player, the recorder and the sampler, whose implementations differ by side (`ros2 bag play` and
  `ros2 bag record` are Python processes, `hypha play` and `hypha record` are Rust). The totals of the stack are the sums over the processes of role `node`; the launcher of ROS 2 is
  reported apart.
- The window of the stack's work is the `start` snapshot (taken just before the player starts: the stack is idle after the settle) to the `tail` snapshot (`TAIL_S`, 3 s after the player
  exits: the stack finishes the last inputs); the `end` snapshot is the player's exit. `unlisted.txt` of a run lists any process of the container that is neither in `pids.txt` nor
  one of the runner's own tools; one that is not empty makes the run invalid. A node, the launcher or the recorder that is gone at the tail ends the run with exit 3 (reason `gone`).
- Once per ROS 2 run, after the `tail` snapshot (so after the start-up, the settle and the window, none of which its dozen DDS participants and CPU may perturb; nothing sets a parameter at run time, so it proves the same as before the player), `ros2/verify_params.py /params --defaults` checks that every parameter of the
  files reached its node with its value and type (`verify_params.txt`, `params_check` in `events.env`); a failure makes the run invalid (reason `params`). The script takes the directory of the parameter files and one flag: `--defaults` also prints, as Markdown, what each node declares beyond the files (the table of `params.py --table`, from the nodes themselves). It has no `--no-daemon` of its own: it asks each node with `ros2 param dump --no-daemon --spin-time 2`, so that no `ros2` daemon starts (a helper process nobody planned for: a run with one is invalid, `daemon_at_end`). It runs after the `tail` snapshot, so after the window, and does not perturb it. Hypha reads its TOML
  directly and has no such step. Hypha's recorder also records the `~/state` of every node (`/<node>/state`, once a second of the
  clock), and the report reads the last one of each (hypha_msgs/NodeState): an input with a dropped sample makes the run invalid. (`hypha doctor` at the tail would find every
  node silent: the clock stops with the player and a state is published only while it runs.) ROS 2 has no counterpart. A run that was not ready (`ready=0`) is invalid (reason `not_ready`).
- The order of the layouts in a round is one of the six permutations of the three (hypha composable multiprocess; hypha multiprocess composable; composable hypha multiprocess; composable multiprocess hypha;
  multiprocess hypha composable; multiprocess composable hypha), round after round; the default is 6 rounds. Over a multiple of 6 rounds every layout stands in every position equally often and,
  within a round, follows each of the others equally often; the first run of a round follows the last of the round before, which is not balanced. A run leaves the VM warm and loaded, and a fixed order
  would give every layout the same predecessor; `compare-autoware.sh --order <rounds>` prints it. Before every run two gates wait for a quiet machine: the host's 1 minute load average and the container VM's own
  (`/proc/loadavg`, read by a throwaway container: it is what the run before left behind); a gate that times out flags the run. The load during the window is context only.
  A run that is invalid for a reason the script can see (exit code, throttling, cache not dropped, `unlisted.txt`, a daemon, not ready, parameters) or that the report derives from
  that run alone (`report.py --check-run <series> <run dir> <layout>`: an empty output, a dropped input, a missing file, a node gone, an unreadable recording; not the output counts, which
  the report compares over all runs) is run once more; the retry stays in the series whatever its outcome, and `why` of `runs.tsv` names all the reasons. If `--check-run` itself fails (a crash, a usage error), the run is not checked and counts as invalid with the reason `check_failed`.
- Fast cores (`HOLD_FAST_CORES`, default 1 on macOS and 0 elsewhere; Hypha issue #113): on a quiet Apple-silicon Mac the host runs the short, periodic bursts of the VM on its efficiency
  cores, which adds CPU seconds to every stack and more to the lighter one, so a series on a quiet host understates the difference in CPU. During every run (a retry too) the script keeps one
  busy loop on each vCPU of the VM that is outside the cpuset of the stack's container (the VM's vCPUs 0..N-1 minus the cpuset: `0,1` for ten vCPUs and cpuset 2-9), in one detached container of
  the pinned alpine image named `pgcmp-<series>-<run>-hold`. That keeps the host on its performance cores, which is what Linux's `performance` governor does on a machine that has one.
  The hold starts after the load gates, the cache drop and the sockstat baseline (that counter is VM-wide and must not see the loops), is removed as soon as the run's container returns, and by the
  script's EXIT, INT and TERM trap. With no vCPU outside the cpuset the hold is off and the script says so. `meta.env` has `hold_fast_cores` and `hold_cpus`, `host_load.txt` of each run
  has `hold=on` or `hold=off`, and the report says which condition the series ran under. A series with the hold and one without are two conditions: compare numbers within one. The effect
  (size, and why the lighter stack loses more) is in #113, not in this file.
- `meta.env` records the compiler and the versions of the libraries of both images (`toolchain_<side>_*`: gcc, libc, libstdc++, PCL, Eigen, and the ROS packages of the ROS 2 side); the
  two sides are not built with the same toolchain, and the report says so.
- The context switches of a thread that exits during the run are lost with it (the kernel counts them per thread and only the live threads are read): ROS 2 processes start and stop
  threads, the Hypha nodes are single-threaded, so the ROS 2 count is a lower bound and Hypha's is not undercounted. CPU ticks are read from the process and keep the time of exited threads.
- `meta.env` holds the sha256 of the twelve Hypha executables and of the SDK's libraries, of the three bags, the image ids and the toolchains.

## The report (`report.py`, `bags.py`)

`python3 compare/autoware/report.py build/compare/autoware/<series> > report.md` reads the run directories of a series (`runs.tsv`, or the directory names), writes `<series>/results.json`
(`layouts.<layout>.{runs[], median, min, max}`, `equal_work`, `invalid[]`, `meta`) and prints the report. The window is the `start` to the `tail` snapshot; stack totals are sums over the
processes of role `node`; launcher, helper, player and recorder are apart. A run is **invalid**, listed with its reason and left out of every median, when: the exit code is not 0; the
container was throttled; `unlisted.txt` is not empty; a ros2 daemon was running at the end; the page cache was not dropped; the stack was not ready before the player started (`not_ready`); on ROS 2 a parameter did not reach its node (`params`); a node, the launcher or
the recorder was gone at the tail or not alive at a point of the window (`gone`; the sums over such a point are n/a, not smaller); an output topic has no message; an output count differs by more
than 1 % from the median over all runs of all layouts that are not invalid for another reason (so a layout that is consistently off invalidates only its own runs); a node log has a WARN or ERROR line about a lost or dropped input (on Hypha not the drop of a staging queue of `ekf_localizer` stamped before `isuzu_initializer` logged `the EKF is activated`: `activate()` empties those queues, so the drop cannot reach the output; without that line every drop counts), or on Hypha the `dropped`
counter of an input in a node's `~/state` is above 0; or a file that these checks need is missing. A run with `gate=timeout` or `vm_gate=timeout` in `host_load.txt` is **flagged** (shown, marked host loaded, counted in the headline); medians use the valid runs, and
only those that are not flagged where a layout has 3 or more. One thing is not derivable and the report says so: `ros2 bag play` prints no count of what it sent and the ROS 2 subscribers keep none (an input drop would show as a short
output count). A process other than the player that is missing from the `start` snapshot makes a run invalid (`missing`: its start-up would count in the window; for the recorder or a helper, a flag and n/a figures); only the player counts from 0. The report also has a per-process CPU table per run and a noise control: the localization nodes are the same processes in both ROS 2 layouts, and a summed CPU that differs by more than 25 % between the two layouts' medians prints a warning that, if that difference is host noise, it exceeds the layout difference only where the layout difference in the stack total is smaller than it (otherwise it calls the two comparable); it always adds that the difference of the shared nodes can also be an effect of the layout itself on those nodes.
The headline memory is the PSS sum of the nodes; the container's anon + shmem, the kernel socket buffers and the load are context. The report also has the start-up figures (time to ready,
CPU and memory at the ready snapshot), the steal of the VM (and says when it is always 0), the toolchains of both images, the order of the layouts per round (balanced only over a multiple of 6 rounds in which each of the six permutations ran equally often) and the VM's load at the gate, and one sentence on whether the performance cores were held. A WARN/ERROR line about a lost or dropped input invalidates a Hypha run; in the ROS 2 launch log it is only a flag. The EKF difference interpolates the Hypha trajectory linearly at the header stamps of each ROS 2 message (the two sides' stamps are not on the same grid).
`bags.py` reads the recordings with the standard library: Hypha's mcap (lz4 chunks, ROS 1 serialised messages) and rosbag2 sqlite3 (CDR); `test_report.py` writes both byte by byte.
The unit tests of `compare/autoware` run in `scripts/test-all.sh` (no argument, or `compare-autoware`), Python 3.11 or later.
