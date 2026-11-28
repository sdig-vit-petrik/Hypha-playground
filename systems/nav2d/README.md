# systems/nav2d: the 2D navigation stack, closed loop

Ten nodes under one `hypha launch`: a plant that drives `/clock`, a robot model, the localization, the
planner and the controller, a velocity mux with a safety lock, the diagnostics, and a mission.

```
nav2d_sim ──/clock, /odom, /scan, /imu, /joint_states──▶ robot_state_publisher ──/tf (base_link → laser, wheels)
   ▲                                                  ├─▶ ekf_localization_node ──/tf (odom → base_link), /odometry/filtered
   │                                                  └─▶ amcl (+ map_server: /map) ──/tf (map → odom), /amcl_pose
   │                                                           │
   └──/cmd_vel── twist_mux ◀──/nav_vel── move_base ◀──────────┘  (odometry, scan, map, TF)
                   ▲  ▲                      ▲
   safety_watchdog ┘  └─ /safety_lock        └── /move_base_simple/goal ── nav2d_mission (the goals; says done)
   (watches the ~/state of amcl, move_base, the EKF)
   diagnostic_aggregator (/diagnostics of amcl and the watchdog)
```

The robot starts at (1, 1) in `maps/room.pgm` (10 m x 8 m, a wall across it with a gap at the top, pillars, a
crate) and drives to two goals, (8.5, 3.5) and (1.5, 6.5): some 100 s of simulated time.

## Run it

```sh
for p in nav2d_sim robot_state_publisher robot_localization map_server amcl move_base twist_mux \
         safety_watchdog diagnostic_aggregator; do scripts/build.sh $p; done
cmake -S systems/nav2d -B build/nav2d -DCMAKE_PREFIX_PATH=.sdk && cmake --build build/nav2d
systems/nav2d/launch/launch.sh up --attach        # one tmux window each; Ctrl-b w lists them
systems/nav2d/launch/launch.sh down
```

## Watch it in Foxglove

`launch.sh up` also starts `hypha foxglove` on **port 8766** (the UR5e demo's is on 8765, in the default domain, so the two run
side by side). In Foxglove Studio: Open connection, Foxglove WebSocket, `ws://localhost:8766`; then Layouts, Import,
`launch/foxglove_layout.json`. The layout has two 3D views: a camera that follows the robot (its model, drawn from
`/robot_description`, which `nav2d_model` publishes; the laser, the local costmap as a red haze, the plan in green, the
local plan in white), and the whole room from above (the map, the global plan, amcl's particles and pose, the goal).
Beside them: a speed gauge, an indicator for the safety lock (green free, red locked), the goal's state over time
(`/move_base/status`), the diagnostics, and the commands before and after twist_mux. The publish tool of the 3D panels
sends a **goal** (`/move_base_simple/goal`) and, with the other mode, a pose estimate for amcl (`/initialpose`): click in
the room view to send the robot there. `launch.sh` runs the mission of `config/nav2d_mission_demo.toml`, which never ends: eight places on both sides
of the wall, visited in a new random order each lap, and a goal that cannot be reached is skipped
(`loop`, `shuffle`, `goal_timeout_s`); `record.sh` runs the one that ends. The layout was written without a Studio
at hand to try it on: if a panel is empty, its topic name is the thing to check against `hypha topic list`.

It runs in its own bus domain (`HYPHA_DOMAIN`, default `nav2d`). `hypha topic echo /ground_truth`,
`/move_base/status`, `/nav2d_mission/done` show it; `hypha foxglove` draws it. The clock is paced to the wall
clock (`config/nav2d_sim.toml`), so the mission takes as long as it says.

Where `map_server` cannot be built (macOS: it needs SDL_image 1.2) `launch.sh` runs `nav2d_map`, a stand-in that
publishes the same latched `/map` from the same `maps/room.yaml`; there is no `static_map` service then, and
`config/amcl.toml` reads the topic (`use_map_topic`) either way. The stand-in is what this was recorded and
developed with; `map_server` itself is checked by the CI of `ports/map_server`, not by this system.

Do not restart one node of a running system. The plant waits for every node that follows `/clock` (any node that
reports joins) and fails the run when one is silent for `timeout_s` (30 s in `config/nav2d_sim.toml`): `launch.sh down`
and `up` again.

## The tests

```sh
scripts/build.sh nav2d          # builds the libraries of the nodes under test, then ctest -R '^nav2d_'
```

`fixtures/mission.mcap` (3 MB) is one run of the mission recorded with `hypha record` (`launch/record.sh`: the
recorder first, on the topics it names, then the system, then the recorder is stopped when the mission says it is
done). The tests replay the inputs of a node out of it (`hypha::testing::McapReplay` into a `StepHarness`, at the
node's rate) and compare what the node sends with what was recorded:

| Test | Node | Replayed in | Compared with |
|---|---|---|---|
| `nav2d_twist_mux_replay_test` | `twist_mux` | `/nav_vel`, `/safety_lock` | `/cmd_vel`: the same 1882 commands, to the bit |
| `nav2d_move_base_replay_test` | `move_base` | `/odometry/filtered`, `/scan`, `/map`, the goals, `/tf` | `/nav_vel` and `/move_base/status`: at most 3 % of the commands differ (1.8 % when recorded), both goals SUCCEEDED |
| `nav2d_amcl_replay_test` | `amcl` | `/scan`, `/map`, `/tf` | `/amcl_pose`: the same 40 poses (to the bit where it was recorded; the test allows 5 cm for another platform's `libm`), ending at the second goal |
| `nav2d_safety_watchdog_replay_test` | `safety_watchdog` | the `~/state` of the three nodes | released and never locked again; locks when one node's states are left out |
| `nav2d_fixture_test` | | | the recording: both goals reached, none aborted, the robot in the room, the commands inside the limits |
| `nav2d_mission_test` | `nav2d_mission` | `StepHarness` | its goals, its resending, done, failed, timeout |

Each replay is also run twice and the two must be identical. What does not match the run to the bit (`move_base`,
`amcl` at a few poses) is the effect of the transforms a live step had read, which depend on when its node had a
turn (`/tf` has three publishers); Hypha issues #364 and #365.

To record again (the tolerances above were set with this fixture): `systems/nav2d/launch/record.sh`.
