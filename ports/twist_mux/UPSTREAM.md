# Upstream: twist_mux

| | |
|---|---|
| URL | https://github.com/ros-teleop/twist_mux.git |
| Branch | `noetic-devel` (the newest ROS 1 branch) |
| Commit | `2ba6c304cb820fb2de43eba00e6fe3a1d2f7da47`, 2024-10-01, subject `Change license to Apache-2.0 (#45)` |
| Package version | 3.1.3 (`package.xml`, tagged in `0115089`) |
| Clone | `.upstream/twist_mux` (full clone, detached at the commit, read-only) |

## Files taken

Copied from the commit with the licence headers kept, then edited as `reports/twist_mux.md` lists.

| Upstream file | Upstream lines | In the port |
|---|---|---|
| `src/twist_mux.cpp` | 166 | `src/twist_mux.cpp` (the logic of `TwistMux`: `hasPriority`, `getLockPriority`, the callback) |
| `src/twist_mux_node.cpp` | 39 | `src/twist_mux_node.cpp` (`main`) |
| `include/twist_mux/twist_mux.h` | 100 | `inc/twist_mux/twist_mux.h` (the class; the handle containers become `VelocityInput` and `LockInput`) |
| `src/twist_mux_diagnostics.cpp` | 95 | not taken (the `/diagnostics` status, issue #217; one comment in `inc/twist_mux/twist_mux.h`) |
| `include/twist_mux/twist_mux_diagnostics.h` | 69 | not taken (issue #217) |
| `include/twist_mux/twist_mux_diagnostics_status.h` | 60 | not taken (issue #217) |
| `include/twist_mux/topic_handle.h` | 209 | not taken: its subscriber and handle classes are glue; the expiry and lock rules move into `VelocityInput::isMasked` and `LockInput::isLocked` |
| `include/twist_mux/utils.h` | 44 | not taken: `clamp` is replaced by the range check of `hypha::constraints::range(0, 255)` |
| `include/twist_mux/xmlrpc_helpers.h` | 111 | not taken: the parameters are read from the TOML file |
| `test/system_blackbox.py` | 128 | re-expressed as `test/test_twist_mux_bus.cpp` (the three cases keep their names and values) |
| `test/rate_publishers.py` | 161 | re-expressed in `test/test_twist_mux_bus.cpp` (`Repeated`, the rates of the cases) |
| `test/system.test` | 7 | re-expressed in `test/test_twist_mux_bus.cpp` (the `emergency_255_false_publisher` at 20 Hz) |
| `test/system_config.yaml` | 23 | `test/twist_mux_test.toml` (the same values, one table per input) |
| `config/twist_mux_topics.yaml`, `config/twist_mux_locks.yaml` | 28 + 28 | `config/twist_mux.toml` (one table per input) |
| `launch/twist_mux.launch` | 30 | not taken as a launch file: its topic remaps are in `config/twist_mux.toml` (`cmd_vel_out` is `/twist_mux/cmd_vel`); the unit is `config/twist_mux.units.toml` |

Not taken, out of scope: `src/twist_marker.cpp` (`twist_marker` node), `scripts/joystick_relay.py`,
`config/joystick.yaml` (the relay's parameters), `launch/` (replaced by the unit file), `package.xml`,
`CMakeLists.txt`, `CHANGELOG.rst`, `README.md`.

## Licence, as the source states it

- `package.xml`: `<license>Apache-2.0</license>` (changed in the HEAD commit).
- File headers: `src/twist_mux.cpp`, `src/twist_mux_node.cpp`, `include/twist_mux/twist_mux.h`,
  `topic_handle.h`, `utils.h`, `twist_mux_diagnostics.{h,cpp}`, `twist_mux_diagnostics_status.h`
  say "Software License Agreement (CC BY-NC-SA 4.0 License)", copyright PAL Robotics, S.L., 2014
  (the `xmlrpc_helpers.h` header says Modified BSD, copyright PAL Robotics, S.L., 2013). The port
  keeps each header of the files it takes unchanged.
- No `LICENSE` file in the repository.
- The package tag (Apache-2.0) and the file headers (CC BY-NC-SA 4.0) disagree. The port states
  both facts and changes neither.
