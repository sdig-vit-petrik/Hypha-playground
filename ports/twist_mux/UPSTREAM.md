# Upstream facts: twist_mux

- URL: https://github.com/ros-teleop/twist_mux.git
- Branch: `noetic-devel` (the newest ROS 1 branch; the clone's HEAD)
- Commit: `2ba6c304cb820fb2de43eba00e6fe3a1d2f7da47` ("Change license to Apache-2.0 (#45)",
  2024-10-01). Package version 3.1.3 (`package.xml`, `CHANGELOG.rst`).
- Files taken (copied from the commit; the node logic is kept, the glue is replaced as in
  `reports/twist_mux.md`):
  - `include/twist_mux/twist_mux.h` (class `TwistMux`, now `inc/twist_mux/twist_mux.h`)
  - `src/twist_mux.cpp` (the node's methods; the selection now in `inc/twist_mux/selection.h`)
  - `src/twist_mux_node.cpp` (`main`)
  - `include/twist_mux/topic_handle.h`: `hasExpired`, `isMasked`, `isLocked`, `callback`
    bodies used by the selection (the handle classes themselves are not ported)
  - `include/twist_mux/utils.h`: `clamp`, replaced by `std::clamp` (same result for `int`)
  - `include/twist_mux/twist_mux_diagnostics.h`, `twist_mux_diagnostics_status.h`,
    `src/twist_mux_diagnostics.cpp`: not ported (no hypha counterpart; `reports/twist_mux.md`)
  - `include/twist_mux/xmlrpc_helpers.h`: not ported (the TOML reader replaces it)
  - `test/system_blackbox.py`, `test/system_config.yaml`, `test/rate_publishers.py`: the cases
    are re-expressed in `test/twist_mux_test.cpp` with the same values
  - `config/twist_mux_topics.yaml`, `config/twist_mux_locks.yaml`: the values of
    `config/twist_mux.toml` (the launch file's defaults; see the renamed lock there)
- Not taken (out of scope): `src/twist_marker.cpp`, `scripts/joystick_relay.py`,
  `launch/twist_mux.launch`, `config/joystick.yaml`. Not copied, read as the reference of the
  cases: `test/system_blackbox.py`, `test/rate_publishers.py`, `test/system.test` (the rostest
  launch; its `rostopic` publisher is the test's own). Replaced: `package.xml`,
  `CMakeLists.txt`, `CHANGELOG.rst`, `README.md`, `.github/` (catkin and CI).
- Licence, as fact:
  - `package.xml`: `<license>Apache-2.0</license>`. The HEAD commit changed this tag, and only
    this tag (`git show --stat HEAD`: `package.xml` alone).
  - File headers: `include/twist_mux/twist_mux.h`, `topic_handle.h`, `utils.h`,
    `twist_mux_diagnostics.h`, `twist_mux_diagnostics_status.h`, `src/twist_mux.cpp`,
    `src/twist_mux_diagnostics.cpp`, `src/twist_mux_node.cpp` and `src/twist_marker.cpp` say
    "Software License Agreement (CC BY-NC-SA 4.0 License)", copyright PAL Robotics, S.L. 2014,
    with a link to the CC BY-NC-SA 4.0 licence.
  - `include/twist_mux/xmlrpc_helpers.h` says "Software License Agreement (Modified BSD
    License)", copyright PAL Robotics, S.L. 2013.
  - No `LICENSE` file in the repository.
  - The `package.xml` tag and the file headers disagree (Apache-2.0 against CC BY-NC-SA 4.0 and
    Modified BSD). The port keeps each file's header unchanged and states no licence of its own.
