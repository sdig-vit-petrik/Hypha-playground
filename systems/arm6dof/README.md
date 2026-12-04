# systems/arm6dof: the UR5e at 1 kHz, with a safety lock and diagnostics

`ports/ur5e_demo` (a UR5e in MuJoCo, a KDL and Ruckig controller) with what a system adds: `safety_watchdog` that
halts the arm, `diagnostic_aggregator`, and a Foxglove layout. Six units under one `hypha launch`, in a bus domain
of their own (`arm6dof`), so it runs beside the UR5e demo and the 2D navigation system.

```
ur5e_sim ──/clock, /joint_states, /tcp_pose──▶ ur5e_control ──/joint_command──▶ ur5e_sim
   │                                              ▲  │  ├─ /target_pose, /tool_path (the trail of the tool)
   │                                              │  │  └─ /diagnostics (tracking error, step time)
   └──/joint_states──▶ robot_state_publisher      │  └─ services: home, pause, demo_mode, set_target
                          (/tf, for the 3D view)   │
   safety_watchdog ──/safety_lock──────────────────┘   (watches the ~/state of ur5e_sim and ur5e_control)
   diagnostic_aggregator (/diagnostics of the controller and the watchdog → /diagnostics_agg)
```

## Run it

```sh
./build.sh arm6dof                                # the ports of systems/arm6dof/ports
systems/arm6dof/launch/launch.sh up --attach      # one tmux window each; Ctrl-b w lists them
systems/arm6dof/launch/launch.sh down
```

Foxglove Studio: Open connection, Foxglove WebSocket, `ws://localhost:8767`; Layouts, Import,
`launch/foxglove_layout.json`. The layout has the arm in 3D (from `/robot_description` and `/tf`, with the trail of
the tool, `/tool_path`, in yellow), an indicator for the lock (green free, red locked), the diagnostics, and the
joint positions and the velocities of the trajectory. The publish tool of the 3D panel sends a pose on `/goal`.

Do not restart one node of a running system: the clock waits for its participants, and the plant ends when one is gone.
Use `down` and `up`.

## The services of the controller

```sh
export HYPHA_DOMAIN=arm6dof
hypha topic pub /ur5e_control/home/request 'id = 1'                          # the arm goes to the joint positions `home` of the parameter file
hypha topic pub /ur5e_control/pause/request 'id = 2' 'request.data = true'   # it brakes within its limits and stands; `false` goes on
hypha topic pub /ur5e_control/demo_mode/request 'id = 3' 'request.data = false'   # it stands at the end of each motion; `true`: the waypoints go on
hypha topic pub /ur5e_control/set_target/request 'id = 4' 'request.target.header.frame_id = "base_link"' \
  'request.target.pose.position = { x = 0.15, y = 0.5, z = 0.3 }' 'request.target.pose.orientation = { x = 1.0, y = 0.0, z = 0.0, w = 0.0 }'
hypha topic echo /ur5e_control/set_target/reply             # the reply of each call carries its id
```

Each service is a request and a reply topic (`ports/request_reply`). A server takes an id once: a second call needs a new id. A call older than 0.5 s is not run. `set_target` answers `success = false` and a reason for a pose out of reach or in another frame.

## The lock

`config/ur5e_control.toml` turns on the lock input of the controller (`/safety_lock`, with `silence_ms = 500`).
`safety_watchdog` sends it in every step: true while `ur5e_sim` or `ur5e_control` is degraded, silent or gone. The arm then
brakes within its limits like a pause and goes on where it was going when the lock ends. A lock that goes silent counts
as locked (the rule of `twist_mux`), so a watchdog that dies stops the arm.

In this system the watchdog is also a participant of the clock (it judges the nodes in simulated time, so a busy
machine does not make it see a node late), and the plant ends the run when a participant is gone: a watchdog that is
killed ends the whole run, rather than leaving the arm locked. Run the watchdog on host time, outside the clock, to
see the lock by silence: the controller's tests (`ports/ur5e_demo/test/test_ur5e_control_step.cpp`) cover it.

## Verified

By hand on macOS: the system comes up, the four services answer on the bus, the lock topic is free, the aggregator
reports the controller and the watchdog OK. The controller's behaviour (services, pause and lock within the limits of
every joint, the trail, the diagnostics) is in the step tests of `ports/ur5e_demo`, the closed loop against a recording in
`test_ur5e_replay.cpp`. Not verified: the layout in Foxglove Studio, and the system on Linux.
