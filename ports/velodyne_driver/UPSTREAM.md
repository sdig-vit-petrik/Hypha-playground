# Upstream: ros-drivers/velodyne (velodyne_driver, velodyne_msgs)

- URL: https://github.com/ros-drivers/velodyne.git
- Branch: `master`. The ROS 1 branches on the remote are `master` and `melodic-devel`.
  `master` is the newer: its last commit is 2023-06-01, `melodic-devel`'s is 2021-05-12, and
  `melodic-devel` is not an ancestor of `master`. The default branch `ros2` is ROS 2 and was
  not used.
- Commit: `29abd0e1361cb7f5eda451d2b51c35eeca45e0d5` (2023-06-01, "Update ROS1 CI to use
  ros-tooling actions. (#520)"). Clone in `.upstream/velodyne_driver`, checked out at this commit.
- Versions (package.xml): velodyne_driver 1.7.0, velodyne_msgs 1.7.0.

## Files taken

Copied from the upstream tree, then edited under the guide (`diff` against the copy gives the
changes):

| Upstream | Port |
|---|---|
| velodyne_driver/include/velodyne_driver/driver.h | include/velodyne_driver/driver.h |
| velodyne_driver/include/velodyne_driver/input.h | include/velodyne_driver/input.h |
| velodyne_driver/include/velodyne_driver/time_conversion.hpp | include/velodyne_driver/time_conversion.hpp |
| velodyne_driver/src/driver/driver.cc | src/driver/driver.cc |
| velodyne_driver/src/driver/velodyne_node.cc | src/driver/velodyne_node.cc |
| velodyne_driver/src/lib/input.cc | src/lib/input.cc |
| velodyne_driver/tests/timeconversiontest.cpp | tests/timeconversiontest.cpp |
| velodyne_msgs/msg/VelodynePacket.msg | msg/VelodynePacket.msg (unchanged) |
| velodyne_msgs/msg/VelodyneScan.msg | msg/VelodyneScan.msg (unchanged) |

Taken as values only: velodyne_driver/cfg/VelodyneNode.cfg (time_offset default 0.0 within
-1.0 to 1.0; enabled default true) and the defaults in driver.cc and input.cc.

## The node and its threads

The node is one `hypha::Node` with a bell. The worker thread of `readLoop` keeps the blocking reads: `poll()` builds one scan
from the packets and moves it into a queue of `kScanQueueDepth` (4) scans, where a full queue drops its oldest scan and
counts it, and rings the bell. The step sends the queued scans on the `velodyne_packets` output and updates the
diagnostics (`DiagnosticUpdater` on an `Output`, as `diagnostics`); only the step calls hypha. Upstream's diagnostics timer
ran on each timeout of a read: the bell has a silence limit of 500 ms, and the step it runs updates the diagnostics when
no scan comes. `VelodyneScan` is an array of packet structs, not a loanable field, so the scan is moved to the step and
serialized once into the slot of the output.

## Not taken

- Nodelet: src/driver/nodelet.cc, nodelet_velodyne.xml, launch/nodelet_manager.launch.
- Rostest files tests/*.test. The three node hertz cases are re-expressed in
  tests/velodyne_node_hertz_test.cpp. The nodelet hertz cases are out of scope, and the
  diagnostics hertz cases are open.
- tests/diagnostic_agg.yaml, src/vdump, mainpage.dox.
- include/velodyne_driver/ring_sequence.h: no user in the node.
- package.xml and CMakeLists.txt files: replaced by ports/velodyne_driver/CMakeLists.txt, which
  keeps the target names (velodyne_input, velodyne_node, time_test) and the source lists.
- Other packages of the repository: velodyne, velodyne_laserscan, velodyne_pointcloud, velodyne_pcl.

## Licence, as the repository states it

- velodyne_driver/package.xml and velodyne_msgs/package.xml: `<license>BSD</license>`.
- COPYING (repository root): "Modified BSD License", with three conditions. The third names
  "the University of Texas at Austin, nor Austin Robot Technology, nor the names of other
  contributors".
- The source headers of the in-scope files are titled "Software License Agreement (BSD License
  2.0)", with the copyright lines of each file (for example "Copyright (C) 2012 Austin Robot
  Technology, Jack O'Quin"). Their third condition reads "Neither the name of
  {copyright_holder} nor the names of its contributors", with the placeholder not filled in.
- There is no LICENSE file on `master`. The `ros2` branch has one, with the BSD 2.0 text.
- Where they disagree: the headers' third condition has a placeholder and names no one, while
  COPYING's third condition names two organisations. The headers call the licence "BSD License
  2.0" and list three conditions. Kept as the repository states it; no licence was chosen.
- README on `master` says the branch works with ROS Kinetic and Melodic. Its CI workflow builds
  Noetic (`build-noetic`, `target-ros1-distro: noetic`).

## Upstream tests in scope

- velodyne_driver/tests/timeconversiontest.cpp: `TimeConversion.BytesToTimestamp`.
- velodyne_driver/tests/pcap_node_hertz.test, pcap_32e_node_hertz.test,
  pcap_vlp16_node_hertz.test: hztest of velodyne_packets, 10 Hz within 3 Hz, 5 s after a 2 s
  wait. They read captures that CMake downloads (class.pcap, 32e.pcap, vlp16.pcap); none of them
  is in the repository, and the port does not download them. The port generates a small capture
  for each model instead.
