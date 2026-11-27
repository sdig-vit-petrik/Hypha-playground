# Compare with ROS 1: robot_localization

Load average (1 minute) of the host at the start of each run: ROS 1 paced 3.28, ROS 1 paced-repeat 3.87, ROS 1 full 3.25, ROS 1 lockstep 2.76, ROS 1 lockstep-repeat 2.89, Hypha paced 3.81, Hypha paced-repeat 3.64, Hypha full 3.1, Hypha lockstep 3.27, Hypha lockstep-repeat 3.81; every one below the limit of 4.

Run on 2026-11-27T04:22:51Z. Load average (1, 5, 15 minutes) of the Docker VM when each container started: ROS 1 paced 0.25 0.25 0.23, ROS 1 paced-repeat 0.21 0.25 0.23, ROS 1 full 0.06 0.19 0.21, ROS 1 lockstep 0.07 0.17 0.20, ROS 1 lockstep-repeat 0.02 0.14 0.18, Hypha paced 0.28 0.26 0.24, Hypha paced-repeat 0.11 0.22 0.22, Hypha full 0.12 0.20 0.21, Hypha lockstep 0.04 0.15 0.19, Hypha lockstep-repeat 0.21 0.18 0.20.

## Setup

|  | ROS 1 | Hypha |
|---|---|---|
| node | released package `ros-noetic-robot-localization 2.7.7-1focal.20250520.014955` (`ros:noetic`, Ubuntu 20.04) | the port, built from source against the SDK of commit `e92bcf76a345` |
| image | `sha256:7d5aa74a440e` | `ghcr.io/sdig-vit-petrik/hypha-builder:7e0b6c31bec7-arm64` (Ubuntu 26.04) |
| command | `/repo/compare/ros/params-node.sh /opt/ros/noetic/lib/robot_localization/ekf_localization_node __name:=ekf_localization_node _frequency:=30.0 _sensor_timeout:=0.1 _two_d_mode:=true _predict_to_current_time:=true _smooth_lagged_data:=false _transform_time_offset:=0.0 _permit_corrected_publication:=false _silent_tf_failure:=false _map_frame:=map _odom_frame:=odom _base_link_frame:=base_link _world_frame:=odom _publish_tf:=true _publish_acceleration:=false _transform_timeout:=0.0 _print_diagnostics:=false _process_noise_covariance:=[0.05,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.05,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.06,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.03,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.03,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.06,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.025,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.025,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.04,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.01,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.01,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.02,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.01,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.01,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.015] _initial_estimate_covariance:=[1e-09,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1e-09,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1e-09,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1e-09,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1e-09,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1e-09,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1.0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1.0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1.0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1.0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1.0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,1.0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.001,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.001,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0,0.001] _odom0:=/wheel/odom _odom0_config:=[false,false,false,false,false,false,true,true,false,false,false,true,false,false,false] _odom0_differential:=false _odom0_relative:=false _odom0_queue_size:=32 _odom0_pose_rejection_threshold:=10.0 _odom0_twist_rejection_threshold:=10.0 _imu0:=/imu/data _imu0_config:=[false,false,false,false,false,true,false,false,false,false,false,true,true,false,false] _imu0_differential:=false _imu0_relative:=false _imu0_queue_size:=32 _imu0_pose_rejection_threshold:=10.0 _imu0_twist_rejection_threshold:=10.0 _imu0_linear_acceleration_rejection_threshold:=10.0 _imu0_remove_gravitational_acceleration:=false ` | `/sdk/e92bcf76a34509c4d28bed323777af2339747cfe/playground/build/robot_localization/ekf_localization_node /repo/ports/robot_localization/../../compare/robot_localization/ekf.toml` |

Host: Darwin 27.2.0 arm64. Docker: Docker Desktop, 10 CPUs, 8214851584 bytes, aarch64. The node runs on VM CPUs 2,3, the probe (and `roscore` on the ROS 1 side) on 4,5; each container may use both sets. Input: 30 s of a vehicle driving a figure of eight (seed 1), an IMU at 100 Hz and odometry at half that rate (the paced and lockstep runs), at 400 Hz and half that (the full run); the same input file for both sides.

### Parameter mapping

| ROS 1 parameter | value | TOML key of the port | value |
|---|---|---|---|
| frequency | `30.0` | `frequency` | `30.0` |
| sensor_timeout | `0.1` | `sensor_timeout` | `0.1` |
| two_d_mode | `true` | `two_d_mode` | `true` |
| predict_to_current_time | `true` | `predict_to_current_time` | `true` |
| smooth_lagged_data | `false` | `smooth_lagged_data` | `false` |
| transform_time_offset | `0.0` | `transform_time_offset` | `0.0` |
| permit_corrected_publication | `false` | `permit_corrected_publication` | `false` |
| silent_tf_failure | `false` | `silent_tf_failure` | `false` |
| map_frame | `map` | `map_frame` | `map` |
| odom_frame | `odom` | `odom_frame` | `odom` |
| base_link_frame | `base_link` | `base_link_frame` | `base_link` |
| world_frame | `odom` | `world_frame` | `odom` |
| publish_tf | `true` | `ports.outputs.tf.topic` | `/tf` |
| publish_acceleration | `false` | `ports.outputs.accel_filtered.topic` | `` |
| transform_timeout | `0.0` | `transform_timeout` | (absent) |
| print_diagnostics | `false` | `print_diagnostics` | (absent) |
| process_noise_covariance | `[0.05, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.05, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.06, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.03, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.03, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.06, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.025, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.025, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.04, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.01, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.01, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.01, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.01, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.015]` | `process_noise_covariance` | `[0.05, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.05, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.06, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.03, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.03, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.06, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.025, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.025, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.04, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.01, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.01, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.02, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.01, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.01, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.015]` |
| initial_estimate_covariance | `[1e-09, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1e-09, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1e-09, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1e-09, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1e-09, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1e-09, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.001, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.001, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.001]` | `initial_estimate_covariance` | `[1e-09, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1e-09, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1e-09, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1e-09, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1e-09, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1e-09, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 1.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.001, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.001, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0.001]` |
| odom0 | `/wheel/odom` | `ports.inputs.odom0.topic` | `/wheel/odom` |
| odom0_config | `[False, False, False, False, False, False, True, True, False, False, False, True, False, False, False]` | `ports.inputs.odom0.config` | `[False, False, False, False, False, False, True, True, False, False, False, True, False, False, False]` |
| odom0_differential | `false` | `ports.inputs.odom0.differential` | `false` |
| odom0_relative | `false` | `ports.inputs.odom0.relative` | `false` |
| odom0_queue_size | `32` | `ports.inputs.odom0.per_step` | `32` |
| odom0_pose_rejection_threshold | `10.0` | `ports.inputs.odom0.pose_rejection_threshold` | `10.0` |
| odom0_twist_rejection_threshold | `10.0` | `ports.inputs.odom0.twist_rejection_threshold` | `10.0` |
| imu0 | `/imu/data` | `ports.inputs.imu0.topic` | `/imu/data` |
| imu0_config | `[False, False, False, False, False, True, False, False, False, False, False, True, True, False, False]` | `ports.inputs.imu0.config` | `[False, False, False, False, False, True, False, False, False, False, False, True, True, False, False]` |
| imu0_differential | `false` | `ports.inputs.imu0.differential` | `false` |
| imu0_relative | `false` | `ports.inputs.imu0.relative` | `false` |
| imu0_queue_size | `32` | `ports.inputs.imu0.per_step` | `32` |
| imu0_pose_rejection_threshold | `10.0` | `ports.inputs.imu0.pose_rejection_threshold` | `10.0` |
| imu0_twist_rejection_threshold | `10.0` | `ports.inputs.imu0.twist_rejection_threshold` | `10.0` |
| imu0_linear_acceleration_rejection_threshold | `10.0` | `ports.inputs.imu0.linear_acceleration_rejection_threshold` | `10.0` |
| imu0_remove_gravitational_acceleration | `false` | `ports.inputs.imu0.remove_gravitational_acceleration` | `false` |

## Functional comparison, real time

Each cell is the largest absolute difference / the RMS difference of the two runs over the time both cover, the state of each interpolated linearly onto a grid of 10 ms (30 s of trajectory, 900 outputs of the ROS 1 and 900 of the Hypha paced run). The noise band is how much a node differs from itself: the first paced run against the repeat. ROS 1 against Hypha is all four pairs of a ROS 1 and a Hypha run of the paced input: the largest maximum and the RMS of all four. The ratio is that RMS over the larger of the two bands' RMS; the mean is the signed mean of ROS 1 minus Hypha over the four. The full run (a different input, four times the rate) has no repeat: it is compared as run.

| variable | ROS 1 against ROS 1 (band) | Hypha against Hypha (band) | ROS 1 against Hypha, four pairs | ratio to the band | mean | full run, ROS 1 against Hypha |
|---|---|---|---|---|---|---|
| x [m] | 3.68e-03 / 1.45e-03 | 2.71e-03 / 5.97e-04 | 4.15e-03 / 1.25e-03 | 0.86 | +8.78e-04 | 9.33e-03 / 3.72e-03 |
| y [m] | 3.81e-03 / 1.22e-03 | 2.40e-03 / 5.79e-04 | 3.81e-03 / 8.53e-04 | 0.70 | -2.26e-04 | 8.12e-03 / 3.60e-03 |
| yaw [rad] | 5.44e-02 / 1.42e-02 | 4.39e-02 / 1.34e-02 | 5.23e-02 / 1.16e-02 | 0.82 | -9.55e-05 | 3.72e-02 / 9.27e-03 |
| vx [m/s] | 4.94e-02 / 1.24e-02 | 5.09e-02 / 1.14e-02 | 5.55e-02 / 9.99e-03 | 0.80 | +2.53e-05 | 5.63e-02 / 1.13e-02 |
| vy [m/s] | 5.13e-02 / 1.29e-02 | 4.86e-02 / 1.25e-02 | 5.61e-02 / 1.05e-02 | 0.81 | +9.40e-05 | 5.13e-02 / 1.18e-02 |
| wz [rad/s] | 4.03e-02 / 9.53e-03 | 3.66e-02 / 8.64e-03 | 3.86e-02 / 7.96e-03 | 0.84 | -1.13e-04 | 2.48e-02 / 5.56e-03 |

`z`, `roll`, `pitch`, `vz`, `wx` and `wy` (zero in 2D mode): the largest absolute value in any run of either side is 0.0e+00.

## Functional comparison, lockstep

| pair | updates in both | updates with every state variable equal bit for bit |
|---|---|---|
| ROS 1 against its repeat | 900 | 5 (0.6 %) |
| Hypha against its repeat | 900 | 900 (100.0 %) |
| ROS 1 against Hypha | 900 | 0 (0.0 %) |
| ROS 1 against Hypha, the repeats | 900 | 0 (0.0 %) |

Largest absolute difference / RMS difference over the updates both runs have; the variances (diagonal of the covariances) as relative differences.

| variable | ROS 1 against its repeat | Hypha against its repeat | ROS 1 against Hypha | ROS 1 against Hypha, the repeats |
|---|---|---|---|---|
| x [m] | 1.78e-14 / 1.22e-14 | 0.00e+00 / 0.00e+00 | 5.72e-07 / 1.70e-07 | 5.72e-07 / 1.70e-07 |
| y [m] | 4.44e-15 / 2.39e-15 | 0.00e+00 / 0.00e+00 | 5.58e-07 / 1.79e-07 | 5.58e-07 / 1.79e-07 |
| yaw [rad] | 1.78e-15 / 2.20e-16 | 0.00e+00 / 0.00e+00 | 4.85e-07 / 1.06e-07 | 4.85e-07 / 1.06e-07 |
| vx [m/s] | 0.00e+00 / 0.00e+00 | 0.00e+00 / 0.00e+00 | 3.05e-07 / 7.05e-08 | 3.05e-07 / 7.05e-08 |
| vy [m/s] | 0.00e+00 / 0.00e+00 | 0.00e+00 / 0.00e+00 | 1.35e-07 / 3.06e-08 | 1.35e-07 / 3.06e-08 |
| wz [rad/s] | 1.11e-16 / 1.71e-17 | 0.00e+00 / 0.00e+00 | 5.65e-07 / 9.03e-08 | 5.65e-07 / 9.03e-08 |
| var_x | 1.62e-15 / 6.73e-16 | 0.00e+00 / 0.00e+00 | 3.58e-06 / 1.40e-07 | 3.58e-06 / 1.40e-07 |
| var_y | 1.36e-15 / 5.91e-16 | 0.00e+00 / 0.00e+00 | 3.58e-06 / 1.40e-07 | 3.58e-06 / 1.40e-07 |
| var_yaw | 1.61e-16 / 3.16e-17 | 0.00e+00 / 0.00e+00 | 5.73e-05 / 1.69e-05 | 5.73e-05 / 1.69e-05 |
| var_vx | 0.00e+00 / 0.00e+00 | 0.00e+00 / 0.00e+00 | 1.25e-05 / 4.04e-06 | 1.25e-05 / 4.04e-06 |
| var_vy | 0.00e+00 / 0.00e+00 | 0.00e+00 / 0.00e+00 | 1.28e-05 / 4.13e-06 | 1.28e-05 / 4.13e-06 |
| var_wz | 4.04e-16 / 5.54e-17 | 0.00e+00 / 0.00e+00 | 3.99e-05 / 1.36e-05 | 3.99e-05 / 1.36e-05 |

## Against the trajectory

Each cell is the largest absolute error / the RMS error of the output (the state at the output's stamp against the trajectory at that time) over the outputs from 2 s on; the first 2 s are the filter finding the speed and the heading it did not start with.

| error | ROS 1 paced | Hypha paced | ROS 1 paced-repeat | Hypha paced-repeat | ROS 1 full | Hypha full | ROS 1 lockstep | Hypha lockstep | ROS 1 lockstep-repeat | Hypha lockstep-repeat |
|---|---|---|---|---|---|---|---|---|---|---|
| position [m] | 6.06e-02 / 2.77e-02 | 5.97e-02 / 2.70e-02 | 6.04e-02 / 2.74e-02 | 6.01e-02 / 2.70e-02 | 4.24e-02 / 2.67e-02 | 3.51e-02 / 2.34e-02 | 6.00e-02 / 2.70e-02 | 6.00e-02 / 2.70e-02 | 6.00e-02 / 2.70e-02 | 6.00e-02 / 2.70e-02 |
| yaw [rad] | 4.98e-02 / 1.42e-02 | 4.97e-02 / 1.41e-02 | 4.19e-02 / 1.42e-02 | 4.97e-02 / 1.45e-02 | 3.77e-02 / 1.13e-02 | 3.48e-02 / 1.10e-02 | 4.97e-02 / 1.44e-02 | 4.97e-02 / 1.44e-02 | 4.97e-02 / 1.44e-02 | 4.97e-02 / 1.44e-02 |
| speed vx [m/s] | 7.08e-02 / 2.28e-02 | 7.09e-02 / 2.29e-02 | 7.62e-02 / 2.29e-02 | 7.67e-02 / 2.33e-02 | 4.59e-02 / 1.68e-02 | 6.22e-02 / 1.69e-02 | 7.67e-02 / 2.33e-02 | 7.67e-02 / 2.33e-02 | 7.67e-02 / 2.33e-02 | 7.67e-02 / 2.33e-02 |
| yaw rate wz [rad/s] | 3.67e-02 / 1.13e-02 | 3.52e-02 / 1.09e-02 | 3.61e-02 / 1.16e-02 | 3.87e-02 / 1.12e-02 | 2.43e-02 / 7.80e-03 | 2.52e-02 / 7.33e-03 | 3.87e-02 / 1.12e-02 | 3.87e-02 / 1.12e-02 | 3.87e-02 / 1.12e-02 | 3.87e-02 / 1.12e-02 |

## Performance

|  | ROS 1 paced | Hypha paced | ROS 1 paced-repeat | Hypha paced-repeat | ROS 1 full | Hypha full |
|---|---|---|---|---|---|---|
| messages sent (IMU and odometry) | 4500 | 4500 | 4500 | 4500 | 18000 | 18000 |
| outputs | 990 | 990 | 990 | 989 | 991 | 990 |
| output rate (frequency 30 Hz) | 30.00 Hz | 30.00 Hz | 30.00 Hz | 30.01 Hz | 30.00 Hz | 30.00 Hz |
| output stamped at or after the message: min | 0.080 ms | 0.007 ms | 0.095 ms | 0.008 ms | 0.156 ms | 0.007 ms |
| median | 17.265 ms | 17.074 ms | 17.027 ms | 16.285 ms | 18.078 ms | 17.226 ms |
| p99 | 34.658 ms | 38.006 ms | 34.632 ms | 37.525 ms | 35.440 ms | 39.399 ms |
| worst | 43.653 ms | 48.050 ms | 44.322 ms | 42.847 ms | 47.379 ms | 49.398 ms |
| CPU of the node, mean | 4.9 % of one CPU | 1.8 % of one CPU | 4.9 % of one CPU | 1.7 % of one CPU | 10.4 % of one CPU | 4.4 % of one CPU |
| CPU of the node, max of 1 s samples | 6.0 % of one CPU | 3.0 % of one CPU | 6.0 % of one CPU | 3.0 % of one CPU | 13.9 % of one CPU | 5.9 % of one CPU |
| resident memory, mean | 12.8 MB | 9.7 MB | 12.7 MB | 10.6 MB | 12.9 MB | 10.9 MB |
| resident memory, max | 12.9 MB | 9.7 MB | 12.7 MB | 10.6 MB | 13.0 MB | 10.9 MB |
| host load (1 minute) at the start | 3.28 | 3.81 | 3.87 | 3.64 | 3.25 | 3.10 |

What the Hypha node counts about itself (its last `~/state` of each run; ROS 1 counts nothing the probe can read):

| Hypha run | `/wheel/odom` dropped / rejected | `/imu/data` dropped / rejected | steps | missed periods | overruns | longest step |
|---|---|---|---|---|---|---|
| paced | 0 / 0 | 0 / 0 | 1020 | 0 | 0 | 3.535 ms |
| paced-repeat | 0 / 0 | 0 / 0 | 990 | 0 | 0 | 4.233 ms |
| full | 0 / 0 | 0 / 0 | 1020 | 0 | 0 | 6.370 ms |

Node log of the full run (what the node itself printed):

- ROS 1: 0 lines, 0 with warn, error or fatal.
- Hypha: 11 lines, 4 with warn, error or fatal:
  - `[2026-11-27T04:25:55.322Z] [WARN] [hypha] hypha: cycle 'ekf_localization_node' input 'odom0' (/wheel/odom) never arrived: no sample for 500 ms, silence_ms = 500`
  - `[2026-11-27T04:25:55.323Z] [WARN] [hypha] hypha: cycle 'ekf_localization_node' input 'imu0' (/imu/data) never arrived: no sample for 500 ms, silence_ms = 500`
  - `[2026-11-27T04:26:26.365Z] [WARN] [hypha] hypha: cycle 'ekf_localization_node' input 'odom0' (/wheel/odom) is stale: newest sample is 542 ms old, silence_ms = 500`
  - `[2026-11-27T04:26:26.366Z] [WARN] [hypha] hypha: cycle 'ekf_localization_node' input 'imu0' (/imu/data) is stale: newest sample is 541 ms old, silence_ms = 500`

## Method and limits

- **Real-time runs.** The probe stamps each message with the wall time at the start of the replay
  plus the row's time and sends it at that time. The filter's timer is the node's own, so which
  messages fall into which update depends on the arrival times, and two runs of one node differ.
  Four runs of the paced input (a ROS 1 pair and a Hypha pair) give the noise band of each side
  from one pair; one pair is a sample of one, not a distribution. The `full` run has a different
  input (four times the rate), so it has no counterpart to measure its noise.
- **Comparison at matched times.** Outputs are stamped with the time of the update, so the outputs
  of two runs are at different times. Each run's state is interpolated linearly onto the same grid
  of the trajectory time (stamp less the start of the replay; the angle the short way round). The
  linear interpolation of the trajectory itself between two points 33 ms apart is off by at most
  7.5e-5 (x), 1.5e-4 (y), 8.5e-5 (yaw), 1.3e-4 (vx) and 2.4e-4 (wz): a floor under every number of
  this comparison that is of that size or less.
- **Lockstep.** Both nodes run on simulated time and the probe sets the clock, so an update sees
  exactly the messages stamped before its time. ROS 1: `/use_sim_time` is set on the master before
  the node starts; the probe publishes `/clock` at the start time, then for each update time of
  the filter (the start plus k periods of 33 333 333 ns) sends the messages stamped before it,
  waits 5 ms for them to cross the sockets, publishes `/clock` at the update time and waits for
  the output of that update before the next step. Hypha: the node has `HYPHA_USE_SIM_TIME=1` and
  the probe is the clock driver (`Cycle::setClockDriver`, replay-flow-control.md 4.5) with a
  step of 5 ms, the participant `ekf_localization_node`: a step sends the rows due and then
  `/clock`; the filter's cycle runs the deadlines of its own grid (multiples of its period) as
  the clock passes them, each seeing the messages sent before it, and the driver's next step
  waits for its acknowledgement. The first clock value is a multiple of the period of the
  filter and of the driver's step, so the grids of the two sides coincide. Outputs are matched
  by the index of the update (their stamp over the period; the stamps of the two sides differ by
  less than 1 us, the rounding of a time in seconds as a double). The Hypha probe sends nothing in
  its first step, which is at the start value and runs before the filter has joined: what it sent
  there was lost when the filter had not subscribed yet (the first IMU sample, in 5 of 14 runs
  before this was changed); the rows due at it go out in the second step, with the same stamps.
- **Latency.** A measurement is "included" in the first output that is stamped at or after the
  measurement's stamp and arrived after the measurement was sent. The filter integrates a message
  in the first update at or after its arrival, so this is a lower bound: an update that falls
  between the stamp and the arrival of a message is counted as including it and does not. It is
  dominated by the period of the filter. The probes' send and receive work and the transports (ROS
  1: TCPROS over loopback, `rospy`; Hypha: iceoryx2, C++) are in it.
- **Measurements dropped.** ROS 1 gives no count that the probe can read (the node is not
  instrumented). The Hypha node's `~/state` has them per input (`dropped`: a sample lost before the
  step took it; `rejected`: refused by the age limit `silence_ms`), in the table above. A lockstep
  run in which the two sides agree to rounding says that neither lost a message there.
- **Errors against the trajectory.** The trajectory is analytic (`generate_input.truth`); the
  sensors add the noise of the input's `sigma_*` columns. Errors are of the output's state at its
  stamp, from 2 s on, and up to the end of the input.
- **CPU and memory** are those of `compare/report.py`: `/proc/<pid>/stat` and `status` of the node
  process once a second for `duration_s` after the probe starts sending. Lockstep runs are not
  measured. Each real-time run happens once: there is no spread to quote besides the pair.
- The ROS 1 probe is Python (`rospy`), the Hypha probe is C++; both ran on the CPUs 4 and 5 of the
  Docker VM, the node on 2 and 3. The ROS 1 side's `roscore` is on the probe's CPUs.

## Notes on the differences (written by hand from the run of 2026-11-27T04:22Z, Hypha commit `e92bcf76a345`)

Not computed by `compare-ros.sh`: they read the tables above and a repeat of the run can change
the numbers and so these sentences. What was run outside the script is marked as such.

- **Real time: no difference outside the band.** For every variable the RMS difference between
  ROS 1 and Hypha is 0.70 to 0.86 of the larger of the two bands, and the largest difference is at
  most 1.13 times the larger band's largest (x 4.2e-3 m against 3.7e-3, vx 5.6e-2 m/s against
  5.1e-2, vy 5.6e-2 against 5.1e-2). The largest differences are about one sensor sigma (yaw 0.02 rad,
  speeds 0.05 m/s): an output at the update time lacks the messages that arrived after the update
  and stamped before it, and which those are differs from run to run. That reading fits the
  lockstep result, where every update has all of them and the two sides agree to 6e-7; it was
  not tested on its own. The full run (a different input) has no repeat; its differences between
  the two sides (x 9.3e-3 m, y 8.1e-3 m, yaw 3.7e-2 rad, vx 5.6e-2 m/s, vy 5.1e-2 m/s, wz 2.5e-2 rad/s)
  are of the size of the paced runs', x and y about twice theirs.
- **Lockstep: Hypha reproduces itself exactly, ROS 1 to rounding, and the two agree to the
  rounding of a time.**
  - Hypha against its repeat: all 12 variables equal bit for bit at all 900 updates.
  - ROS 1 against its repeat: at most 1.8e-14 (x), one unit in the last place from the second
    update on, 5 of 900 updates equal bit for bit. The stamps are equal. Unexplained. A
    guess, not tested: Eigen 3.3 (ROS 1) vectorises products by the alignment of the data, which
    changes between runs; the port is built with Eigen 5.0.
  - ROS 1 against Hypha: at most 5.7e-7 in x, 4.9e-7 in yaw, 3.6e-6 in the relative variance of
    x. This is the conversion of a time to a double. The filter takes its times as seconds in a
    double, at about 1.7e9 s one unit in the last place is 2.4e-7 s, and `ros::Time::toSec()` (the
    seconds plus 1e-9 times the nanoseconds) and `hypha::Time::seconds()` (the nanoseconds over
    1e9) differ by exactly that unit for 1457 of the 5500 stamps of the input and the update
    times (computed offline in Python); a velocity of 1.2 m/s over 2.4e-7 s is 3e-7 m. Outside the
    script, the lockstep run of the first 8 s of the input was repeated on both sides with the start
    value 166 666.665 s (one unit of the last place is 2.9e-11 s): over 240 updates ROS 1 and Hypha
    differ by at most 5.3e-15 in x, 2.8e-14 in y, 3.3e-16 in the quaternion, 1.1e-16 in the yaw rate,
    exactly 0 in vx and vy, and by at most 6e-16 relative in the variances. So the filter, the
    preparation of the measurements and the frames agree; the difference of 5.7e-7 comes from the
    clocks of the two frameworks, not from the port.
- **Against the trajectory: the same size on both sides.** In the paced runs the RMS error of the
  position is 2.7e-2 m on both sides (the largest 6.1e-2 and 6.0e-2 m), of the yaw 1.4e-2 rad, of the
  speed 2.3e-2 m/s and of the yaw rate 1.1e-2 rad/s; the lockstep runs of the two sides have the same
  values (position 2.70e-2 m, largest 6.00e-2 m), and the full run, with four times the samples, has
  smaller ones on both. The errors are those of the sensors, the rest is the filter's.
- **Latency is the update period.** The median of 16.3 to 18.1 ms is half of 33.3 ms on both sides: a
  measurement waits for the next update. The 99th percentile is 3 to 4 ms higher on the Hypha side
  (37.5 to 39.4 ms against 34.6 to 35.4 ms); the worst case, 43 to 49 ms, is not. The steps of the Hypha cycle start
  less regularly: the interval between the stamps of consecutive outputs has a standard deviation of
  3.9 to 4.4 ms (from 20 to 46 ms), the ROS 1 timer's 1.2 to 1.3 ms (from 24 to 42 ms), both with
  the same mean of 33.3 ms. That is the larger tail. The cause of the jitter is not known; it was
  not looked into (a guess: the wake-up of a host-time cycle in the Docker VM).
- **Performance.** The output rate is the `frequency`, 30.00 Hz, on both sides. The Hypha node uses
  1.7 to 1.8 % of a CPU against 4.9 % for ROS 1, and 4.4 % against 10.4 % at four times the
  rate; resident memory is 9.7 to 10.9 MB against 12.7 to 13.0 MB. Not explained; the numbers
  are the node process alone. The Hypha node reports no dropped sample, no rejected sample, no
  missed period and no overrun in all three real-time runs; ROS 1 reports nothing the probe can
  read, so its drops are not known. All ten runs were at a host load below 4.
- **The warnings of the Hypha log** are the two state changes of each input: "never arrived" in the
  first 500 ms (the node starts about a second before the probe sends) and "stale" after the
  last sample (the input ends). ROS 1 prints nothing.
- **An earlier run the same day (04:13Z) had a stall that did not come back.** The report of that
  run was replaced by this one. The Hypha paced run, started at a host load of 5.7, sent no output
  for 0.92 s at trajectory time 23.5 s and for about 1 s at 30.5 s, with 55 missed periods and 14
  odometry and 61 IMU samples dropped by the node (its own counters), while the probe sent on time; the
  longest step was 22 ms. The other real-time runs of that run had all their outputs, and four more Hypha paced runs
  outside the script at host loads of 2.5 to 3.4 had no gap over 0.1 s and no drop. Cause unknown; one event is not
  a result.
- **Hypha's clock driver loses what its first step sends (found by this comparison).** In the first
  lockstep runs the Hypha side differed from itself: at the first update the filter lacked the first
  IMU sample in 5 of 14 runs (the position at the first update 0.0350 m instead of 0.0411 m; ROS 1
  run on the input without that sample reproduces the first value to 3e-7). The first step of a clock
  driver is at the start value (`time.now` = start) and runs before the filter has joined, so what it
  sent was lost when the filter had not subscribed yet. With the same data shifted by 5 or by 10 ms,
  so that the first step sends nothing, 0 of 18 runs lost anything; with the first IMU sample
  removed, 0 of 8. The probe sends nothing in its first step now (the rows due go out in the
  second, with the same stamps); 8 of 8 short runs and both lockstep runs of this report are
  identical.
- **Not done.** The 3D variant (roll and pitch): both nodes support it, but the harness has one
  configuration per port, and a second one would be a larger change than this port needed. No
  measurement of dropped samples on the ROS 1 side.

