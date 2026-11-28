# Upstream: none (three libraries and a model)

`ur5e_demo` is not a port of a ROS 1 package: two small nodes written here against the Hypha
SDK, around libraries that do the work. No file of another project is copied into this
directory, except the generated ones named below.

## What is used

| What | Where from | Licence | How |
|---|---|---|---|
| MuJoCo | https://github.com/google-deepmind/mujoco, tag `4.0.1` | Apache-2.0 | built from source by `FetchContent` (the library only: no viewer, no examples); `ur5e_sim` |
| Ruckig | https://github.com/pantor/ruckig, tag `v0.9.2` (community version) | MIT | built from source by `FetchContent`, without the cloud client; `ur5e_control` |
| KDL (`orocos_kdl`) | the system (`brew install orocos-kdl`, `liborocos-kdl-dev`), found by pkg-config | LGPL-2.1-or-later | linked dynamically; `ur5e_control` |
| the UR5e model | https://github.com/google-deepmind/mujoco_menagerie, commit `79a68d43c43bf2a2b281495be4c0fe7759506db2`, directory `universal_robots_ur5e` | BSD-3-Clause, copyright 2018 ROS Industrial Consortium (its `LICENSE`); a simplified MJCF derived from the Universal Robots description of ROS-Industrial | fetched, not committed, by `scripts/fetch-vendor.sh` into `.upstream/ur5e_demo/mujoco_menagerie` (the `.obj` meshes are 30 MB); `ur5e_sim` loads `ur5e.xml`, and a viewer reads the meshes |

The versions are the ones the port was tested with. MuJoCo 3.3.7 does not compile with GCC 15
(`-Werror=discarded-qualifiers` in `engine_print.c`), which 4.0.1 does.

## Generated files

`tools/mjcf_to_urdf.py` makes, from `ur5e.xml` of the commit above:

| File | What |
|---|---|
| `model/ur5e.urdf` | the arm as a URDF: the same bodies, joint frames, axes and ranges as the simulation, and the visual meshes of the model (`{assets}/<mesh>.obj`, replaced by `ur5e_sim` with the `file://` URL of the model's directory when it publishes `/robot_description`). `robot_state_publisher` reads it, so the TF it publishes is the pose of the bodies in MuJoCo |
| `config/ur5e_chain.toml` | the chain from `base_link` to `tool0`, for KDL: the same numbers, one table per joint |
| `test/golden_kinematics.toml` | the pose of the model's `attachment_site` at six joint positions, from MuJoCo itself (`mujoco` 4.0.1 for Python): `test/test_kinematics.cpp` checks KDL's forward kinematics against them to 1e-8 |

The velocity limit of the URDF is 3.14159 rad/s (UR5e, 180 degrees/s), the effort limits the
`forcerange` of the model's actuators. The URDF has no inertia or collision geometry: the physics
is MuJoCo's, and the URDF is for TF and the 3D view.

## How the model is used

- The joints are the model's position servos (`kp` 2000 or 500 and `kv` 400 or 100 of the MJCF): a
  command is a target position and the arm follows it with a lag of about 0.2 s of the larger
  joints. This is the model's, not a choice made here.
- `gravity_compensation = true` (the default of `config/ur5e_sim.toml`) sets `gravcomp` of every
  body on the spec before the compile, so the servos need not hold the weight of the arm up (a UR
  does that in its controller). With it off the shoulder lift droops by `torque / kp`; the test
  `WithoutGravityCompensationTheServosSag...` shows it. MuJoCo applies gravity compensation only
  if the compiled model has any, so it cannot be set on the model afterwards.
- The model's own timestep (2 ms) is replaced by the clock step (1 ms) divided by `substeps`.

## Licence of this port's own code

No upstream file: the licence is that of this repository, which has none of its own at present.

## The recorded closed loop

`fixtures/closed_loop.mcap` (1.9 MB, zstd) is the loop recorded once by `launch/record.sh`: `ur5e_control`,
`ur5e_sim` and `robot_state_publisher` on a domain of their own, `/joint_command` and `/joint_states` for 8.9 s
of the clock at 1 kHz (the arm through its first waypoints). It is data, made with the parameter files of
`config/` as they are; record it again, and nothing else, when a parameter file or a library changes the
trajectory on purpose. `test/test_ur5e_replay.cpp` replays it into each node with `hypha::testing::McapReplay`
and compares what the node sends with what the loop recorded (1e-9 rad for the controller, 1e-6 rad for
the plant; on the machine that recorded it the controller matches exactly and the plant to 8e-16 rad).
