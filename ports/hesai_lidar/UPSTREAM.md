# Upstream: hesai_lidar

- URL: https://github.com/HesaiTechnology/HesaiLidar_ROS_2.0.git
- Branch: master
- Commit: 3d54078a3d770004ef30ec2cacc26673f4172b22 (`Merge pull request #123 from ForStack/ci/add-legacy-distros`)
- Package: `hesai_ros_driver` 1.5.0 (`package.xml:3-4`); driver version 2.0.12 (`CMakeLists.txt:8-10`)
- Vendor SDK: submodule `src/driver/HesaiLidar_SDK_2.0`, pinned at 357ff14c0b4486d21ac0de0b218e34546276cacb (`git submodule status`)
- Clone: `.upstream/hesai_lidar` (with submodules; read-only after the clone)

## Files taken

Copied into `msg/`, byte for byte (`cmp` against the upstream file is equal):

| Upstream | Port |
|---|---|
| `msg/UdpPacket.msg` | `msg/UdpPacket.msg` |
| `msg/UdpFrame.msg` | `msg/UdpFrame.msg` |
| `msg/LossPacket.msg` | `msg/LossPacket.msg` |
| `msg/Ptp.msg` | `msg/Ptp.msg` |
| `msg/Firetime.msg` | `msg/Firetime.msg` |

Read, in scope, not yet ported (the port waits for the SDK, see below):

- `node/hesai_ros_driver_node.cc` (116 lines): the node executable, ROS 1 branch.
- `src/manager/node_manager.h` (59) and `src/manager/node_manager.cc` (113): the source manager.
- `src/manager/source_driver_ros1.hpp` (426): the ROS 1 source driver class.

Read, shared with ROS 2, not copied: `src/manager/source_drive_common.hpp` (103, no ROS include),
`src/utility/yaml_reader.hpp` (48, no ROS include).

Out of scope (ROS 2): `src/manager/source_driver_ros2.hpp`, `msg/msg_ros2/`, `node/hesai_ros_driver_node.cu` (CUDA variant of the node).

## Licence

- `LICENSE:1-4`: "Copyright (C) 2023 Hesai Technology Co., Ltd." with the Modified BSD text.
- `package.xml:7`: `<license>BSD</license>`.
- Headers say "Modified BSD License" (`node/hesai_ros_driver_node.cc:3-4`, `src/manager/source_driver_ros1.hpp:3-4`).
- The SDK `LICENSE` (`src/driver/HesaiLidar_SDK_2.0/LICENSE:1-4`) is the same Modified BSD text.
- All agree. No licence file is copied into the port yet.

## Vendor SDK: build on macOS arm64 (blocked, not patched)

The SDK at 357ff14 was configured out of tree (`cmake -S <sdk> -B build/hesai_lidar_probe -DDISENABLE_TEST_CC=ON -DCMAKE_BUILD_TYPE=Release`) with no other option set. OpenSSL 3.6.4 was found by CMake (`WITH_PTCS_USE` stays ON), so no OpenSSL/PTC option was turned off. Build fails:

- `ptcClient_lib`: `libhesai/PtcParser/include/ptc_1_0_parser.h:84-87`, `use of undeclared identifier 'htobe32'` (4 errors; four translation units include it).
- `source_lib` (and so `serialClient_lib`): `libhesai/Source/src/serial_source.cc:154`, `TCGETS2`; `:168`, `CBAUD`; `:178`, `TCSETS2`.

Three lines of what a patch would need, not applied: `htobe32` needs a macOS byte-order header; the serial code uses Linux-only termios2 ioctls; both must be guarded or replaced in the SDK before it can be built as static libraries here.

Built: `log_lib`, `platutils_lib`. Not built: `ptcClient_lib`, `source_lib`, `serialClient_lib`. `udpParser_lib` and `lidar_lib` are interface libraries and need those to link.

## Port status

The port builds the message package `hesai_ros_driver` and the sensor hand-over test. The node and the manager are not ported because they need the SDK's `HesaiLidarSdk` and cannot link. The SDK is not vendored into `ports/hesai_lidar`.
