# Upstream: move_base

| | |
|---|---|
| URL | https://github.com/ros-planning/navigation.git |
| Branch | `noetic-devel` (the newest ROS 1 branch) |
| Commit | `f44bb1fc2810399165115cc98b530fe4b9397c18`, 2025-06-04, subject `Eol work (#1269)` |
| Packages | `move_base/`, `costmap_2d/`, `navfn/`, `base_local_planner/`, `voxel_grid/`, `clear_costmap_recovery/`, `rotate_recovery/` of that repository, version 1.17.3 (`package.xml`) |
| Clone | `.upstream/map_server` (the whole repository: `map_server`, `amcl` and these are one clone) |
| `angles` | https://github.com/ros/angles.git, commit `d2f5e3c0d09d52c28b982723f5d4d1b106babe94`, 2025-04-10, `1.9.14` (`.upstream/angles`), the one header `angles/angles.h` |

The licence is BSD (Willow Garage, Fetch Robotics, and the others of each file's header); every
copied or edited file keeps its header. `angles.h` is BSD (Willow Garage).

One port, one process, one cycle: `move_base`, whose costmaps, global planner, local planner and
recovery behaviors are libraries the node holds, as upstream's are plugins `move_base` loads.

## Files taken

**17 files copied byte for byte** (`cmp` equal), with their licence headers:

| Upstream file | In the port |
|---|---|
| `angles/include/angles/angles.h` (ros/angles) | `inc/angles/angles.h` |
| `costmap_2d/include/costmap_2d/{array_parser,cost_values,costmap_math}.h`, `src/{array_parser,costmap_layer,costmap_math}.cpp` | `inc/costmap_2d/`, `src/costmap_2d/` |
| `navfn/include/navfn/{navfn,potarr_point}.h` | `inc/navfn/` |
| `base_local_planner/include/base_local_planner/{costmap_model,line_iterator,map_cell,trajectory,trajectory_inc}.h`, `src/{costmap_model,map_cell,trajectory}.cpp` | `inc/base_local_planner/`, `src/base_local_planner/` |

**Copied and edited** (the algorithms are upstream's; the edits are the glue named below). The
number is the lines of `diff` (both sides) against upstream:

| File | Diff | Edit |
|---|---:|---|
| `costmap_layer.h`, `base_local_planner/{world_model,map_grid}.h`, `footprint_helper.{h,cpp}`, `trajectory_planner.h` | 1 to 8 | an include (`<ros/...>`, `<Eigen/Core>`, `planar_laser_scan.h`, the message `Position2DInt`) replaced; `Eigen::Vector3f` is a `std::array<float, 3>` (its only use) |
| `layer.{h,cpp}`, `costmap_2d.{h,cpp}`, `layered_costmap.{h,cpp}`, `inflation_layer.{h,cpp}` | 5 to 60 | `boost::` to `std::`, `ROS_*` to `HYPHA_LOG_*`, `ros::Time` to `hypha::Time` (the time of the update is given: `LayeredCostmap::setTime`), `initialize(parent, name, params)` takes a `hypha::ConfigView` and not a `NodeHandle` and tf2 buffer, no dynamic_reconfigure |
| `navfn/navfn.cpp` | 71 | log macros only (the potential, the path and the gradient are upstream's, untouched) |
| `base_local_planner/{map_grid,trajectory_planner}.{h,cpp}` | 14 to 117 | log macros, `ROS_ASSERT` to an exception; `TrajectoryPlanner::reconfigure` and its `boost::mutex` are gone (the constructor takes every parameter; nothing changes them at run time), `tf2::getYaw` to `Transform::yaw()` |
| `voxel_grid/voxel_grid.{h,cpp}` | 17 to 19 | log macros, `ROS_ASSERT` to an exception |
| `costmap_2d/footprint.{h,cpp}` | 28 to 129 | `makeFootprintFromParams` reads a `hypha::ConfigView` (the footprint string `"[[x, y], ...]"` or `robot_radius`), not the parameter server |
| `costmap_2d/voxel_layer.{h,cpp}` | 46 to 133 | parameters of `cfg/VoxelPlugin.cfg` read from the table; observations are `vector<Point32>`, not `PointCloud2`; the two topics (`voxel_grid`, `clearing_endpoints`) are handed to the node (`takeVoxelGrid`, `takeClearingEndpoints`) |
| `costmap_2d/{observation,observation_buffer,static_layer,obstacle_layer}.{h,cpp}` | 53 to 402 | see the glue below: no tf2 `MessageFilter`, no `laser_geometry`, no subscriptions; the layer is given the message and the transforms |

**Rewritten** (same functions, same order of steps, same arithmetic; the ROS glue replaced):

| Port file | Upstream | What |
|---|---|---|
| `src/move_base_node.cpp`, `inc/move_base/move_base_node.h` | `move_base/src/move_base.cpp` (1208 lines) | `MoveBaseNode`: `executeCycle`, `planThread` (as `planStep`), `planService`, `clearCostmapWindows`, `goalToGlobalFrame`, `isQuaternionValid`, `resetState` keep their names and logic |
| `src/costmap_2d/costmap_2d_ros.cpp`, `inc/costmap_2d/costmap_2d_ros.h` | `Costmap2DROS` | the layered costmap, its footprint, its pose of the robot (with `transform_tolerance`), its update and publish rates |
| `src/costmap_2d/costmap_2d_publisher.cpp`, `.h` | `Costmap2DPublisher` | the whole grid when the size or origin changed, the window that changed otherwise (`costmap_updates`) |
| `src/navfn/navfn_ros.cpp`, `inc/navfn/navfn_ros.h` | `NavfnROS` | the wrapper: `makePlan`, `getPlanFromPotential`, `computePotential`, `validPointPotential`, `makePlanService`, the potential cloud |
| `src/base_local_planner/trajectory_planner_ros.cpp`, `.h` | `TrajectoryPlannerROS` | `computeVelocityCommands`, `rotateToGoal`, `stopWithAccLimits`, `setPlan`, `isGoalReached`, `checkTrajectory`, `scoreTrajectory` |
| `src/base_local_planner/goal_functions.cpp`, `.h` | `goal_functions` | all but `publishPlan`; the tf2 buffer is a lookup of the transform of a frame in the global frame |
| `src/base_local_planner/map_grid_visualizer.cpp`, `.h` | `MapGridVisualizer` | builds the `cost_cloud`; the node sends it |
| `src/recovery_behaviors.cpp`, `inc/move_base/recovery_behaviors.h` | `clear_costmap_recovery`, `rotate_recovery` | the two behaviors; the rotation, which was a loop of `ros::Rate`, is a state stepped once a cycle |

Without an upstream counterpart: `inc/move_base/transform.h` (the rigid transform `tf2::Transform` was
used for), `inc/move_base/service_policy.h` (the limits of `make_plan`), `inc/base_local_planner/Position2DInt.h`
(upstream's message of two `int64`, never published), `src/move_base_main.cpp`, `msg/` (`MoveBaseStatus`,
`RecoveryStatus`), `msg_map/OccupancyGridUpdate.msg` (the `map_msgs` message, which the SDK has not),
`msg_costmap/VoxelGrid.msg` (upstream's, unchanged), `config/move_base.toml`, `tools/rosout_to_hypha_log.py`
(the script that turned `ROS_*(...)` calls into `HYPHA_LOG_*(...)`).

Not taken: `move_base_node.cpp`, `planner_test.xml`, the `cfg/*.cfg` of `dynamic_reconfigure` (their
defaults are in the code and in `config/move_base.toml`), `package.xml`, `CMakeLists.txt`,
`CHANGELOG.rst`, and the packages `global_planner`, `carrot_planner`, `dwa_local_planner`,
`move_slow_and_clear`, `fake_localization`, which `move_base` names as plugins and does not need.

## What the glue became

| Upstream | Port |
|---|---|
| `actionlib::SimpleActionServer<MoveBaseAction>` with its `executeCb` loop on `ros::Rate` | a cycle at `controller_frequency`: a goal on `/move_base_simple/goal`, a cancel on `/move_base/cancel`, and `/move_base/status` (`MoveBaseStatus`: state, phase, text, the goal, the pose of the robot) in place of the goal's status, feedback and result; a goal while one is active preempts it |
| the planner thread, woken by a condition variable | the planner runs in the step that needs a plan, after the controller's part of it (a plan longer than the period delays that step's commands) |
| `pluginlib` for the planners, layers and recovery behaviors | fixed: `navfn/NavfnROS`, `base_local_planner/TrajectoryPlannerROS`; the layers `static`, `obstacle`, `voxel`, `inflation` (by their upstream class names or the short name); the behaviors `clear_costmap`, `rotate`; any other is a `ConfigError` at the start |
| `dynamic_reconfigure` | none: parameters are read once, from the file (their defaults are those of the `.cfg`, which held at start-up) |
| `tf2_ros::Buffer`, `MessageFilter`, `transform()` | a `hypha::Transforms` port; a scan or cloud waits (up to 100, oldest dropped) for its transforms, as the filter held it; `transform_tolerance` ages the pose of the robot as upstream's |
| subscriptions of the observation sources, by their `topic` | one input for each source, named as the source, its topic in `[ports.inputs.<source>]` (LaserScan or PointCloud2); the `topic` key of the source is read and unused |
| `laser_geometry::projectLaser` | the projection of its default (the beams of range in [`range_min`, `range_max`), at their angle) |
| `Costmap2DPublisher` on `costmap`, `costmap_updates`, `footprint` | `Output`s of the node: `global_costmap`, `global_costmap_updates`, `global_published_footprint` (and the local ones); the footprint comes in on `global_footprint`, `local_footprint` |
| `~/make_plan` of move_base and of `NavfnROS` | two `Requests<nav_msgs::GetPlan>` with a policy of 64 KiB responses (`inc/move_base/service_policy.h`) |
| the `visualize_potential` and `cost_cloud` topics | outputs `potential`, `cost_cloud`, on when their `[ports.outputs.*]` table names a topic |
| the old `PointCloud` message (`clearing_endpoints`) | a `PointCloud2` of x, y, z (the SDK has no `PointCloud`) |

## What differs, and why

* **The recovery behaviors stop the base when they are done** (`publishZeroVelocity`). Upstream left the
  last command to a base that stopped by its own timeout; a base that has none would turn on.
* **Plans and grids are `imageQos` outputs** (one publisher, 2 subscribers): a typed subscriber declares
  `hypha::imageQos` too. Hypha has no hook for a new subscriber, so `Costmap2DPublisher` cannot send the
  current grid to it: `always_send_full_costmap = true` (the shipped file) sends the whole grid each time.
* **`y_vels`**: upstream's `.cfg` default is `"-0.3,-0.1,0.1,-0.3"` (a typo of the loader's `0.3`); the
  port takes `-0.3, -0.1, 0.1, 0.3`.
* **Not ported, because the SDK has not the message or the plugin ports are separate packages**: sources
  of the old `PointCloud` message; the planners and behaviors of other packages.
* **Not covered by a test**: the oscillation timeout, the controller-patience abort (both are ported
  as upstream wrote them), `shutdown_costmaps`, and the rolling window of a global costmap.

## Tests

**Upstream's own tests**, in `test/upstream/`, one executable each (`ctest`: `upstream_*`):

| Test | Package | State |
|---|---|---|
| `array_parser_test`, `coordinates_test` | costmap_2d | byte for byte |
| `line_iterator_test`, `map_grid_test` (with `wavefront_map_accessor.h`), `voxel_grid_tests` | base_local_planner, voxel_grid | byte for byte (`map_grid_test` takes gtest's `main`: it has none) |
| `footprint_helper_test` | base_local_planner | 4 diff lines: `Eigen::Vector3f` is `base_local_planner::Vector3f` |
| `path_calc_test` | navfn | 3 diff lines: the path of the costmap file; and `read_pgm_costmap.cpp` (53 diff lines) reads the PGM itself, where upstream linked netpbm (a system library the builder image has not) |
| `inflation_tests`, `obstacle_tests` | costmap_2d | 45 and 29 diff lines, with `costmap_2d/testing_helper.h` (67): the layers are made with a `ConfigView` and no tf2 buffer, the inflation radius is set on the layer where the test set it on the parameter server, `main` makes the (empty) parameter file the layers read, and the static layer is given `TenByTen.pgm` as `map_server` loaded it, where upstream's launch file started a `map_server` |
| data: `willow_costmap.pgm`, `TenByTen.{pgm,yaml}` | navfn, costmap_2d | byte for byte |

Not carried: `costmap_2d/test/module_tests.cpp` (upstream's CMake does not build it: its constructor is
long gone), `static_tests`, `footprint_tests`, `costmap_tester` (they need a running ROS master, a
`tf2_ros::TransformListener`, publishers and a bag), `velocity_iterator_test` and `trajectory_generator_test`
(of the dwa planner's classes, which are not here), `clear_tester` (the same need), the `.launch` files.

**This port's own tests**: `test/test_move_base_libs.cpp` (the footprint helpers, the grid, the costmap of
the shipped file, navfn, the rollout planner, the age of the pose), `test/test_move_base_step.cpp`
(`StepHarness`: a room with a wall, exact laser scans, a robot that obeys `/cmd_vel`: a drive round the wall
to the goal, plan and status, cancel, preemption, an invalid goal, a goal in another frame, a goal no path
leads to and the four recovery behaviors, a laser that stops, laser and cloud and voxel sources, the
services, refused configurations), and `test/test_move_base_bus.cpp` (the node on the bus, in real time:
the goal, the plan, the commands, a cancel, the services). Upstream's rostests need Stage and a bag, which
this port does not have; the step and bus tests are their equivalent.
