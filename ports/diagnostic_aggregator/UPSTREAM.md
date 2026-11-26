# Upstream facts: diagnostic_aggregator

- URL: https://github.com/ros/diagnostics.git
- Branch: `noetic-devel` (the newest ROS 1 branch; `master` is the other branch of the repository).
- Commit: `e0c1beece30e47f41dcc305c73b04b739c5f9736` ("Merge pull request #684 from
  tfoote-ros-wiki-migration-forks/ros-wiki-migration-diagnostic_analysis", 2026-11-10). Package
  `diagnostic_aggregator`, version 1.12.1 (`package.xml`). The clone is in `.upstream/diagnostic_aggregator`.
- Files taken (copied from the commit; the logic is kept, the glue is replaced as in
  `reports/diagnostic_aggregator.md`):
  - `src/aggregator.cpp`, `src/analyzer_group.cpp`, `src/generic_analyzer.cpp`,
    `src/discard_analyzer.cpp`, `src/downgrade_analyzer.cpp`, `src/ignore_analyzer.cpp`,
    `src/status_item.cpp`, `src/aggregator_node.cpp` (`main`).
  - `include/diagnostic_aggregator/`: `aggregator.h`, `analyzer.h`, `analyzer_group.h`,
    `discard_analyzer.h`, `downgrade_analyzer.h`, `generic_analyzer.h`,
    `generic_analyzer_base.h`, `ignore_analyzer.h`, `other_analyzer.h`, `status_item.h`
    (now under `inc/diagnostic_aggregator/`).
  - Not in the scope list of the brief, but compiled into the library and listed in its
    `analyzer_plugins.xml`: `DowngradeAnalyzer` (ported with the others).
- Not taken: `analyzer_plugins.xml` (the type list is `createAnalyzer` in `src/analyzer_group.cpp`),
  `CMakeLists.txt`, `package.xml`, `demo/` and `scripts/add_analyzers` (out of scope),
  `gtest-1.7.0/` (vendored gtest, not used), `test/launch/`, `test/*.yaml`, `test/*.py`
  (re-expressed in `test/` as described in `reports/diagnostic_aggregator.md`),
  `test/analyzer_loader.cpp` (re-expressed as `test/analyzer_loader_test.cpp`).
  Replaced: `CMakeLists.txt`, `package.xml`.
- Licence, as fact:
  - `package.xml`: `<license>BSD</license>`, no version.
  - File headers: every `.cpp` and `.h` the port keeps says "Software License Agreement (BSD
    License)", copyright Willow Garage, Inc., 2009 (`aggregator.*`, `analyzer*.h`, `generic_analyzer*`,
    `other_analyzer.h`, `status_item.*`, `aggregator_node.cpp`) or 2010 (`discard_*`,
    `downgrade_*`, `ignore_*`). The `downgrade_analyzer.cpp` header names Tim Clephas as author.
  - No `LICENSE` file in the package or the repository root. The only `LICENSE` file is the one
    of the vendored `gtest-1.7.0/`, which the port does not take.
  - Package tag and file headers agree (BSD). The port keeps each file header unchanged.
