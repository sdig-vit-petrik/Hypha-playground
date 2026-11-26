# Upstream facts: map_server

- URL: https://github.com/ros-planning/navigation.git
- Branch: `noetic-devel` (the newest ROS 1 branch; the clone's HEAD)
- Commit: `f44bb1fc2810399165115cc98b530fe4b9397c18` (2025-06-04, "Eol work (#1269)")
- Package directory: `map_server/` in that repository. `package.xml` version 1.17.3;
  `CHANGELOG.rst` top entry 1.17.3 (2023-01-10).
- Files taken (copied from the commit, unchanged, then edited as the guide allows; see
  `reports/map_server.md` for each change):
  - `map_server/src/main.cpp` (node; the class moved to `include/map_server/map_server_node.h`,
    and `src/main.cpp` now holds only `main`)
  - `map_server/src/image_loader.cpp`
  - `map_server/include/map_server/image_loader.h`
  - `map_server/test/utest.cpp`, `map_server/test/test_constants.cpp`, `map_server/test/test_constants.h`
  - `map_server/test/testmap.yaml`, `testmap2.yaml`, `testmap.png`, `testmap.bmp`, `testmap2.png`,
    `spectrum.png`
  - `map_server/test/rtest.cpp`: the reference of `test/rtest_map_server.cpp` (re-expressed, not copied)
- Not taken (out of scope or replaced): `src/map_saver.cpp` and `scripts/crop_map` (out of
  scope); `test/consumer.py` (Python, out of scope); `test/rtest.xml` (rostest launch, replaced
  by the hypha test); `CHANGELOG.rst`, `package.xml`, `CMakeLists.txt` (catkin, replaced).
- Service definitions: the upstream package uses `nav_msgs/GetMap` and `nav_msgs/LoadMap`, which
  are defined in ros/common_msgs (not in this repository). The definitions were taken from
  `ros/common_msgs` branch `noetic-devel`, files `nav_msgs/srv/GetMap.srv` and
  `nav_msgs/srv/LoadMap.srv`, and changed only by the `request_id` identifier (see the
  reports). The port's copies are `srv/GetMap.srv` and `srv/LoadMap.srv`, in package
  `map_server_msgs`.
- Licence, as fact:
  - No `LICENSE` file in the repository root or in `map_server/`.
  - `package.xml`: `<license>BSD</license>`.
  - File headers (`main.cpp`, `image_loader.cpp`, `image_loader.h`, `test/*.cpp`): "Copyright
    (c) 2008, Willow Garage, Inc.", the three-clause BSD text. They agree with `package.xml`.
    The `Author:` lines name Brian Gerkey. The `Copyright` holder is Willow Garage, Inc.
