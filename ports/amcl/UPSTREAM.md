# Upstream: amcl

| | |
|---|---|
| URL | https://github.com/ros-planning/navigation.git |
| Branch | `noetic-devel` (the newest ROS 1 branch) |
| Commit | `f44bb1fc2810399165115cc98b530fe4b9397c18`, 2025-06-04, subject `Eol work (#1269)` |
| Package | `amcl/` of that repository, version 1.17.3 (`package.xml`) |
| Clone | `.upstream/map_server` (the whole repository: `map_server` and `amcl` are one clone) |

## Files taken

20 files are copied from the commit **byte for byte** (`cmp` equal), with their licence headers.

| Upstream file | In the port |
|---|---|
| `include/amcl/pf/{pf,pf_kdtree,pf_pdf,pf_vector,eig3}.h` | `inc/amcl/pf/` |
| `include/amcl/map/map.h` | `inc/amcl/map/map.h` |
| `include/amcl/sensors/{amcl_sensor,amcl_odom,amcl_laser}.h` | `inc/amcl/sensors/` |
| `src/include/portable_utils.hpp` | `inc/portable_utils.hpp` |
| `src/amcl/pf/{pf_kdtree,pf_vector,eig3}.c` | `src/amcl/pf/` |
| `src/amcl/map/{map,map_range,map_store}.c`, `map_cspace.cpp` | `src/amcl/map/` |
| `src/amcl/sensors/{amcl_sensor,amcl_odom,amcl_laser}.cpp` | `src/amcl/sensors/` |

Two files are copied and **edited**, and the edits are the only ones to upstream's libraries:

| File | Edit |
|---|---|
| `src/amcl/pf/pf.c` | `pf_alloc` called `srand48(time(NULL))`: removed. The generator was reseeded from the wall clock at each filter, so no two runs were alike and nothing could decide them. |
| `src/amcl/pf/pf_pdf.c` | `pf_pdf_gaussian_alloc` called `srand48(++pf_pdf_seed)` from a counter of the process: removed, with the counter. A run then depended on how many filters the process had made before (two runs of one process differed, two processes agreed). |

The node seeds the generator once, with `srand48(random_seed)` of the parameter file; the same
inputs then give the same poses (`TheSameInputsGiveTheSamePoses`). This matters to a replay.

Rewritten, in place of upstream's `src/amcl_node.cpp` (1656 lines):

| Port file | What |
|---|---|
| `inc/amcl/amcl_node.h`, `src/amcl_node.cpp` | the node: every function of `AmclNode` keeps its name, its order of steps and its arithmetic; the ROS glue is replaced (below) |
| `src/amcl_main.cpp` | `main` is one `hypha::runNode` call |
| `inc/amcl/transform.h` | the rigid transform that `tf2::Transform` was used for |
| `srv/GetMap.srv` | map_server's `GetMap.srv`, so that `map_server_msgs/GetMap` is one type on the bus |
| `config/amcl.toml` | the parameters of the node and of `cfg/AMCL.cfg`, with their defaults |

Not taken: `map_draw.c` and `pf_draw.c` (RTK drawing, compiled out upstream), `cfg/AMCL.cfg`
(`dynamic_reconfigure`; its defaults are in `config/amcl.toml`), `examples/`, `package.xml`,
`CMakeLists.txt`, `CHANGELOG.rst`, and the tests below.

## What the glue became

| Upstream | Port |
|---|---|
| a `tf2_ros::MessageFilter` on `scan` that holds a scan until the transform of its stamp is there | the scan is the trigger; one whose transform of odom to base at its stamp is not there yet waits in a queue of 100 (oldest dropped) and is tried again after 5 ms, in a step that the node asks for (`setDeadline()`), or with the next scan; any other failure to look it up drops it |
| `tf2_ros::Buffer` and `transform()` | a `hypha::Transforms` port; `lookup()` at the stamp of the scan, `lookupLatest()` for the laser's static place |
| `tf2_ros::TransformBroadcaster` | an `Output<TFMessage>`; one transform of map to odom per scan, stamped `scan + transform_tolerance` |
| `ros::service::call("static_map")` in a loop until it succeeds | a `request_reply::Client<GetMap>` (`ports/request_reply`): one call at the start, the reply read in a later step, another call 0.5 s after a refusal or 5 s without a reply, none once there is a map |
| `advertiseService` of `global_localization`, `request_nomotion_update`, `set_map` | `request_reply::Server` ports (request and reply topics), answered in the step that reads them |
| `diagnostic_updater::Updater` | `hypha::DiagnosticUpdater` over an `Output<DiagnosticArray>`: the same task, "Standard deviation", `WARN "Too large"` above `std_warn_level_*` |
| the 15 s `ros::Timer` that warns of no scans | a `hypha::companions::CycleTimer` polled in the step |
| `ros::Time::now()` | the time of the step |
| the parameter server, with a default for each | the parameter file, with the same defaults and the ranges of `cfg/AMCL.cfg` |

## Differences

- **Planar.** The pose of the base in the odom frame, and of an initial pose in the past, is computed from
  the whole 3-D transform of TF; the filter uses x, y and yaw of it, as upstream. The laser's
  place on the base uses x, y and the yaw of the mounting, from the whole transform.
- **A model that is none of upstream's** (`laser_model_type`, `odom_model_type`) is a `ConfigError`, where upstream
  warned and used the default.
- **A map that is no map** (data of another size than width x height, or no resolution) is logged and
  ignored, where upstream read past its data.
- **A scan waits for the transform** only while TF has not got that far (`AfterBuffer`, or a frame not
  yet known): a stamp older than the buffer (10 s), or a transform the buffer refused, drops the scan.
  tf2's filter kept a scan until it had waited as long as its queue allowed.
- **`transform_tolerance`, `initial_pose_*` and the rest** are read once, at the start: `dynamic_reconfigure`
  is not ported. Not taken: `gui_publish_rate` (upstream never used it), `save_pose_rate` and the saving
  of the pose to the parameter server (a parameter file has no counterpart; `initial_pose_*` is read at
  the start), `bag_scan_period` and `--run-from-bag` (`hypha play` and `hypha::testing::McapReplay`).
- **Initial pose with a stamp of 0** is the pose of now: no transform is applied to it.
- Upstream's `use_map_topic` is kept: the map is then an `Arrivals` input, `[ports.inputs.map]`.

## Tests

Upstream's tests of amcl are `rostest`s: `basic_localization_stage`, `global_localization_stage`,
`set_initial_pose`, `set_initial_pose_delayed`, `small_loop_prf`, `small_loop_crazy_driving_prg` and
their `_corrected` variants, `texas_*` and `rosie_multilaser`. They run the Stage simulator and play bags
of the 2008 Willow Garage runs; neither is here. They are not taken. `test/` has the same scenarios in a
world of its own (`world.h`: a hall with no symmetry, a route through it, the scans and the odometry of
the robot with the odom frame at a known place in the map):

| Upstream | Here |
|---|---|
| `basic_localization_stage` | `ItLocalizesFromTheLaserAndTheOdometry` (step), `ItGetsTheMapFromTheServiceAndLocalizesTheRobot` (bus) |
| `global_localization_stage` | `GlobalLocalizationSpreadsTheParticles...`, `TheFilterFindsItselfAgainAfterGlobalLocalization` |
| `set_initial_pose`, `set_initial_pose_delayed` | `ASetPoseOnInitialposeIsTheNewMean...`, `ASetPoseMovesWithTheOdometryFromItsStampToNow`, `ASetPoseBeforeTheMapIsApplied...` |
| `small_loop_*` (drift, crazy driving) | `AnOdometryThatDriftsIsCorrected...` |
| `rosie_multilaser` (a laser mounted otherwise) | `ALaserMountedUpsideDownLocalizesAsWell` |

## Licence, as the source states it

- `package.xml`: `<license>LGPL</license>`.
- File headers: the libraries say "Player - One Hell of a Robot Server", copyright 2000 Brian Gerkey
  and Kasper Stoy (and Andrew Howard in `pf*`), GNU Lesser General Public License version 2.1 or
  later; `src/amcl_node.cpp` says copyright 2008 Willow Garage, Inc., LGPL 2.1 or later. They agree
  with `package.xml`. The port keeps each header; the copies of `amcl_node.h` and `amcl_node.cpp`
  carry the header of `src/amcl_node.cpp`, since they are its translation.
- No `LICENSE` file in `amcl/`. `transform.h` and `amcl_main.cpp` are new.
