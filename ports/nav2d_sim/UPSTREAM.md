# Upstream: none

`nav2d_sim` is not a port of a ROS 1 package. It is the plant of the 2D navigation stack of
this repository (`robot_state_publisher`, `twist_mux`, `map_server`, `robot_localization`, and
`amcl` and `move_base` to come): a simulator that closes the loop, written here against the
Hypha SDK, and no file of another project is copied.

## What it stands for

The ROS 1 simulators of such a stack, Stage (`stage_ros`) or Gazebo with `diff_drive_controller`,
are a physics engine and a world. This one is the least that serves a navigation stack: a
differential-drive robot on the plane in a `nav_msgs/OccupancyGrid`, with no random number
anywhere, so that two runs of the same commands are one run.

| This port | In ROS 1 |
|---|---|
| `DiffDrive` (arc of constant `v` and `w`, acceleration limits, wheels, wheel odometry) | `diff_drive_controller` over a simulated base |
| `GridMap::raycast` | the laser model of Stage |
| the `/scan`, `/odom`, `/imu` and `/joint_states` outputs | what `stage_ros` and `gazebo_ros` publish |
| the step as the clock step, `/clock` driven by `hypha::ClockDriverOptions` | `rosbag play --clock`, or Gazebo's `/clock` |

## Algorithms and conventions

- The ray cast is Amanatides and Woo, "A Fast Voxel Traversal Algorithm for Ray Tracing"
  (Eurographics 1987), in the cells of the grid.
- The frames, units and sign conventions are REP 103 and REP 105 (x forward, y left, z up;
  `map`, `odom`, `base_link`), the laser's `+inf` for no return and `-inf` for a wall nearer than
  `range_min` are REP 117, the IMU's acceleration along z is REP 145.
- The parameters of `config/nav2d_sim.toml` are those of a TurtleBot3 Burger (ROBOTIS e-Manual
  specifications): wheel radius 0.033 m, wheel separation 0.160 m, 0.22 m/s and 2.84 rad/s, the
  LDS-01 laser (360 beams of 1 degree, 0.12 to 3.5 m), a collision disk of 0.105 m. The scan
  rate (10 Hz here), the accelerations and the covariances are choices of this port.

## Licence

No upstream file: the licence is that of this repository, which has none of its own at present.
The figures above are specifications of a product, not code.
