# Compare with ROS 1: imu_filter_madgwick

**Preliminary: host under load.** The 1 minute load average of the host at the start of the four runs was: ROS 1 paced 33.58, ROS 1 full 47.36, Hypha paced 29.67, Hypha full 34.32 (a final measurement needs every run below 4). Read the timing and CPU numbers as an order of magnitude, not as a result.

Run on 2026-11-26T22:50:48Z. Load average (1, 5, 15 minutes) of the Docker VM when each container started: ROS 1 paced 7.99 5.98 6.02, ROS 1 full 2.74 4.79 5.60, Hypha paced 4.45 5.31 5.80, Hypha full 2.81 4.54 5.48.

## Setup

|  | ROS 1 | Hypha |
|---|---|---|
| node | released package `ros-noetic-imu-filter-madgwick 1.2.7-1focal.20250521.003233` (`ros:noetic`, Ubuntu 20.04) | the port, built from source against the SDK of commit `a0de6106b692` |
| image | `sha256:fd20dae2eade` | `ghcr.io/sdig-vit-petrik/hypha-builder:7e0b6c31bec7-arm64` (Ubuntu 26.04) |
| command | `/opt/ros/noetic/lib/imu_filter_madgwick/imu_filter_node __name:=imu_filter_node _gain:=0.1 _zeta:=0.0 _mag_bias_x:=0.0 _mag_bias_y:=0.0 _mag_bias_z:=0.0 _orientation_stddev:=0.0 _stateless:=false _reverse_tf:=false _fixed_frame:=odom _world_frame:=enu _remove_gravity_vector:=false _yaw_offset:=0.0 _declination:=0.0 _constant_dt:=0.0 _time_jump_threshold:=0.0 _use_mag:=true _publish_tf:=true _publish_debug_topics:=false ` | `/sdk/a0de6106b692056fb1b0f238da324c817f7732f4/playground/build/imu_filter_madgwick/imu_filter_node /repo/ports/imu_filter_madgwick/config/imu_filter_madgwick.toml` |

Host: Darwin 27.2.0 arm64. Docker: Docker Desktop, 10 CPUs, 8214851584 bytes, aarch64. The node runs on VM CPUs 2,3, the probe (and `roscore` on the ROS 1 side) on 4,5; each container may use both sets. Input: 30 s of the same synthetic IMU and magnetometer sequence (seed 1), replayed at 10 Hz (paced runs) and 200 Hz (full runs), the same input file for both sides.

### Parameter mapping

| ROS 1 parameter | value | TOML key of the port | value |
|---|---|---|---|
| gain | `0.1` | `gain` | `0.1` |
| zeta | `0.0` | `zeta` | `0.0` |
| mag_bias_x | `0.0` | `mag_bias_x` | `0.0` |
| mag_bias_y | `0.0` | `mag_bias_y` | `0.0` |
| mag_bias_z | `0.0` | `mag_bias_z` | `0.0` |
| orientation_stddev | `0.0` | `orientation_stddev` | `0.0` |
| stateless | `false` | `stateless` | `false` |
| reverse_tf | `false` | `reverse_tf` | `false` |
| fixed_frame | `odom` | `fixed_frame` | `odom` |
| world_frame | `enu` | `world_frame` | `enu` |
| remove_gravity_vector | `false` | `remove_gravity_vector` | `false` |
| yaw_offset | `0.0` | `yaw_offset` | `0.0` |
| declination | `0.0` | `declination` | `0.0` |
| constant_dt | `0.0` | `constant_dt` | `0.0` |
| time_jump_threshold | `0.0` | `time_jump_threshold` | `0.0` |
| use_mag | `true` | `ports.inputs.mag.topic` | `/imu/mag` |
| publish_tf | `true` | `ports.outputs.tf.topic` | `/tf` |
| publish_debug_topics | `false` | `ports.outputs.rpy_filtered.topic` | `` |
| publish_debug_topics | `false` | `ports.outputs.rpy_raw.topic` | `` |
| publish_debug_topics | `false` | `ports.outputs.orientation_filtered.topic` | `` |

## Functional equivalence

Outputs are joined by `header.stamp`; a quaternion is compared up to sign.

### Paced run, 10 Hz (the comparison of the outputs)

| output | ROS 1 | Hypha | both | ROS 1 only | Hypha only |
|---|---|---|---|---|---|
| /imu/data | 300 | 300 | 300 | 0 | 0 |
| /tf | 300 | 300 | 300 | 0 | 0 |

`/imu/data` on ROS 1 only: 0 rows.

`/imu/data` on Hypha only: 0 rows.

| field | largest absolute difference | at stamp_ns | note |
|---|---|---|---|
| orientation_x | 2.104e-05 | 1700000009700000000 | up to sign; sign flipped at 0 stamps |
| orientation_y | 1.573e-05 | 1700000009600000000 | up to sign; sign flipped at 0 stamps |
| orientation_z | 7.748e-06 | 1700000010200000000 | up to sign; sign flipped at 0 stamps |
| orientation_w | 2.091e-06 | 1700000010700000000 | up to sign; sign flipped at 0 stamps |
| tf_rotation_x | 2.104e-05 | 1700000009700000000 | up to sign; sign flipped at 0 stamps |
| tf_rotation_y | 1.573e-05 | 1700000009600000000 | up to sign; sign flipped at 0 stamps |
| tf_rotation_z | 7.748e-06 | 1700000010200000000 | up to sign; sign flipped at 0 stamps |
| tf_rotation_w | 2.091e-06 | 1700000010700000000 | up to sign; sign flipped at 0 stamps |
| orientation_covariance_0 | 0.000e+00 | 1700000006300000000 | exactly equal at 300 of 300 stamps |
| orientation_covariance_1 | 0.000e+00 | 1700000006300000000 | exactly equal at 300 of 300 stamps |
| orientation_covariance_2 | 0.000e+00 | 1700000006300000000 | exactly equal at 300 of 300 stamps |
| orientation_covariance_3 | 0.000e+00 | 1700000006300000000 | exactly equal at 300 of 300 stamps |
| orientation_covariance_4 | 0.000e+00 | 1700000006300000000 | exactly equal at 300 of 300 stamps |
| orientation_covariance_5 | 0.000e+00 | 1700000006300000000 | exactly equal at 300 of 300 stamps |
| orientation_covariance_6 | 0.000e+00 | 1700000006300000000 | exactly equal at 300 of 300 stamps |
| orientation_covariance_7 | 0.000e+00 | 1700000006300000000 | exactly equal at 300 of 300 stamps |
| orientation_covariance_8 | 0.000e+00 | 1700000006300000000 | exactly equal at 300 of 300 stamps |
| angular_velocity_x | 0.000e+00 | 1700000006300000000 | exactly equal at 300 of 300 stamps |
| angular_velocity_y | 0.000e+00 | 1700000006300000000 | exactly equal at 300 of 300 stamps |
| angular_velocity_z | 0.000e+00 | 1700000006300000000 | exactly equal at 300 of 300 stamps |
| linear_acceleration_x | 0.000e+00 | 1700000006300000000 | exactly equal at 300 of 300 stamps |
| linear_acceleration_y | 0.000e+00 | 1700000006300000000 | exactly equal at 300 of 300 stamps |
| linear_acceleration_z | 0.000e+00 | 1700000006300000000 | exactly equal at 300 of 300 stamps |

Text fields that differ: `frame_id` at 0 stamps, `tf_frames` at 0 stamps.

Largest difference of all fields: 2.104e-05 (`orientation_x`, stamp_ns 1700000009700000000). Compared: 300 stamps of `/imu/data`, 300 of `/tf`.

### Full run, 200 Hz (as run: a node that lost a sample went on from a different state)

| output | ROS 1 | Hypha | both | ROS 1 only | Hypha only |
|---|---|---|---|---|---|
| /imu/data | 5893 | 6000 | 5893 | 0 | 107 |
| /tf | 5896 | 6000 | 5896 | 0 | 104 |

`/imu/data` on ROS 1 only: 0 rows.

`/imu/data` on Hypha only: 107 rows, input rows [2215, 4719, 4720, 4752, 4753, 4842, 4843, 4844, 4845, 4846] and more.

| field | largest absolute difference | at stamp_ns | note |
|---|---|---|---|
| orientation_x | 1.250e-02 | 1700000010380000000 | up to sign; sign flipped at 0 stamps |
| orientation_y | 4.909e-03 | 1700000010380000000 | up to sign; sign flipped at 0 stamps |
| orientation_z | 2.084e-02 | 1700000010380000000 | up to sign; sign flipped at 0 stamps |
| orientation_w | 7.450e-03 | 1700000010400000000 | up to sign; sign flipped at 0 stamps |
| tf_rotation_x | 1.250e-02 | 1700000010380000000 | up to sign; sign flipped at 0 stamps |
| tf_rotation_y | 4.909e-03 | 1700000010380000000 | up to sign; sign flipped at 0 stamps |
| tf_rotation_z | 2.084e-02 | 1700000010380000000 | up to sign; sign flipped at 0 stamps |
| tf_rotation_w | 7.450e-03 | 1700000010400000000 | up to sign; sign flipped at 0 stamps |
| orientation_covariance_0 | 0.000e+00 | 1700000028675000000 | exactly equal at 5893 of 5893 stamps |
| orientation_covariance_1 | 0.000e+00 | 1700000028675000000 | exactly equal at 5893 of 5893 stamps |
| orientation_covariance_2 | 0.000e+00 | 1700000028675000000 | exactly equal at 5893 of 5893 stamps |
| orientation_covariance_3 | 0.000e+00 | 1700000028675000000 | exactly equal at 5893 of 5893 stamps |
| orientation_covariance_4 | 0.000e+00 | 1700000028675000000 | exactly equal at 5893 of 5893 stamps |
| orientation_covariance_5 | 0.000e+00 | 1700000028675000000 | exactly equal at 5893 of 5893 stamps |
| orientation_covariance_6 | 0.000e+00 | 1700000028675000000 | exactly equal at 5893 of 5893 stamps |
| orientation_covariance_7 | 0.000e+00 | 1700000028675000000 | exactly equal at 5893 of 5893 stamps |
| orientation_covariance_8 | 0.000e+00 | 1700000028675000000 | exactly equal at 5893 of 5893 stamps |
| angular_velocity_x | 0.000e+00 | 1700000028675000000 | exactly equal at 5893 of 5893 stamps |
| angular_velocity_y | 0.000e+00 | 1700000028675000000 | exactly equal at 5893 of 5893 stamps |
| angular_velocity_z | 0.000e+00 | 1700000028675000000 | exactly equal at 5893 of 5893 stamps |
| linear_acceleration_x | 0.000e+00 | 1700000028675000000 | exactly equal at 5893 of 5893 stamps |
| linear_acceleration_y | 0.000e+00 | 1700000028675000000 | exactly equal at 5893 of 5893 stamps |
| linear_acceleration_z | 0.000e+00 | 1700000028675000000 | exactly equal at 5893 of 5893 stamps |

Text fields that differ: `frame_id` at 0 stamps, `tf_frames` at 0 stamps.

Largest difference of all fields: 2.084e-02 (`orientation_z`, stamp_ns 1700000010380000000). Compared: 5893 stamps of `/imu/data`, 5896 of `/tf`.

## Performance (200 Hz, full run)

|  | ROS 1 | Hypha |
|---|---|---|
| input rate | 200.00 Hz | 200.01 Hz |
| output rate | 196.43 Hz | 200.01 Hz |
| outputs / inputs | 5893 / 6000 | 6000 / 6000 |
| latency min | 0.108 ms | 0.050 ms |
| latency median | 0.747 ms | 0.288 ms |
| latency p99 | 33.602 ms | 3.638 ms |
| latency worst | 70.547 ms | 19.237 ms |
| CPU of the node, mean | 6.9 % of one CPU | 3.4 % of one CPU |
| CPU of the node, max of 1 s samples | 10.8 % of one CPU | 4.9 % of one CPU |
| resident memory, mean | 12.3 MB | 9.6 MB |
| resident memory, max | 12.3 MB | 9.6 MB |
| samples lost (sent, no `/imu/data`) | 107 (1.78 %) | 0 (0.00 %) |
| samples sent in a burst (< 1 ms after the one before) | 416 | 807 |
| lost samples that were sent in a burst | 74 | 0 |

Node log of the full run (what the node itself printed):

- ROS 1: 7 lines, 0 with warn, error or fatal.
- Hypha: 20 lines, 3 with warn, error or fatal:
  - `[2026-11-26T22:52:51.579Z] [WARN] [imu_filter_node] Detected jump back in time of 0.0 s. Resetting IMU filter.`
  - `[2026-11-26T22:53:12.202Z] [WARN] [hypha] hypha: cycle 'imu_filter_node' input 'imu_raw' (/imu/data_raw) is stale: newest sample is 1008 ms old, silence_ms = 1000`
  - `[2026-11-26T22:53:12.208Z] [WARN] [hypha] hypha: cycle 'imu_filter_node' input 'mag' (/imu/mag) is stale: newest sample is 1008 ms old, silence_ms = 1000`

## Method and limits

- Each node runs twice: a paced run at a low rate, where a node should lose no sample, for the
  comparison of the outputs, and a full run at the nominal rate for the performance numbers. A
  node that loses an input sample continues from another filter state than one that did not, so the
  outputs of a lossy run do not compare sample by sample; the full run is compared as run and
  its lost stamps are counted.
- All runs are in the same Docker VM on a laptop, one after the other, each alone in its
  container with the same cpuset. The probe runs in the same container as its node, on other
  VM CPUs. Other work on the host (load average above) and in the VM shares the machine's
  caches, memory bandwidth and thermal budget; pinning does not isolate that. Each run
  happens once: there is no spread to quote.
- The probe replays the input file at the rate of the run against a monotonic schedule. For each row
  it publishes the magnetometer message and then the IMU message with the same stamp. The stamps
  are the ones in the file, not the clock, so the filter sees the same `dt` on both sides.
- Latency is `t_received - t_sent` of `/imu/data` for the same `header.stamp`: `t_sent` is taken
  just before the IMU publish call, `t_received` on entering the callback of the output. It
  therefore includes the probe's publish and receive work, the transport both ways (ROS 1: TCPROS
  over loopback; Hypha: iceoryx2 shared memory) and the node's step. It is not the node's step
  time.
- The ROS 1 probe is Python (`rospy`), the Hypha probe is C++. The serialisation, the GIL and the
  deserialisation of the Python probe are inside the ROS 1 latency; the C++ probe of the Hypha
  side has a smaller cost of its own in the same places. The ROS 1 probe receives on callback threads, the Hypha probe on the thread that sends.
- The node's CPU share and resident memory come from `/proc/<pid>/stat` and `/proc/<pid>/status`
  once a second during the `duration_s` seconds after the probe starts sending, by
  `compare/sample_process.sh`. CPU time is counted in clock ticks of 10 ms, so a 1 s sample
  has a resolution of 1 %. `roscore` and the probe are not in the numbers.
- A probe that wakes late (host load) sends the samples it owes one after the other, a burst.
  Both probes do this. The table counts the bursts and, among the lost samples, those sent in one.
- "Samples lost" counts input rows with no `/imu/data` output with the same stamp. It does not
  say where the sample was lost (the probe's output queue, the transport, the node, the
  node's pairing rule).
- The nodes are not instrumented. The Hypha port is built Release (`CMAKE_BUILD_TYPE=Release`);
  the ROS 1 binary is the one the package archive ships.

## Notes on the differences (written by hand; an experiment outside `compare-ros.sh`)

Measured on the paced run of the report of 2026-11-26, Hypha commit `f8572bf6302a`. Not
repeated by the script.

The two nodes differ by up to about 2e-5 in the orientation on the paced run, where neither
node lost a sample. To see where that comes from, the same input file went through a 30 line
program (not in this repository) that calls the filter classes of each side directly: the
node's start (`StatelessOrientation::computeOrientation` of the first sample, `setOrientation`),
`dt` from the stamps, `madgwickAHRSupdate` for every row, orientation printed with 17 digits.
The upstream sources (`.upstream/imu_filter_madgwick`, the ROS 1 `imu_filter.cpp` and
`stateless_orientation.cpp`) were built in the ROS image with g++ 9.4.0, the port's copies
(`ports/imu_filter_madgwick`, `imu_filter.cpp` and `stateless_orientation.cpp` as ported) in the
Hypha builder with g++ 15.2.0, each with `-O2`, `-O2 -ffp-contract=off` and, for the port, `-O3`.
Largest absolute difference of the orientation over the 300 stamps of the paced run:

| compared | largest difference |
|---|---|
| ROS 1 node vs program, upstream source, g++ 9.4 `-O2` | 0 (bit for bit) |
| Hypha node vs program, port source, g++ 15.2 `-O3` (the port's Release build) | 0 (bit for bit) |
| ROS 1 node vs Hypha node | 2.104e-05 |
| upstream g++ 9.4 vs port g++ 15.2, both `-O2 -ffp-contract=off` | 0 (bit for bit) |
| upstream g++ 9.4 vs port g++ 15.2, both `-O2` | 1.391e-06 |
| port g++ 15.2 `-O2` vs `-O3` | 1.965e-05 |
| port g++ 15.2 `-O2` vs `-O2 -ffp-contract=off` | 9.989e-06 |

So on this input the node's start, its `dt` and the filter classes agree in logic, and the
difference of the two nodes is produced by how the unchanged filter source was compiled
(floating-point contraction and optimisation level of the two toolchains): the filter amplifies
rounding differences to this size. The program covers the filter only, not the node's pairing of
the magnetometer message, the output messages or the transport; the orientation of each node
equals the program's bit for bit, so on this input none of them changes the value.

