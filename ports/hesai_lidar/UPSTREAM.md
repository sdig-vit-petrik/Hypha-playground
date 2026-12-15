# Upstream: hesai_lidar

- URL: https://github.com/HesaiTechnology/HesaiLidar_ROS_2.0.git
- Branch: master
- Commit: 3d54078a3d770004ef30ec2cacc26673f4172b22 (`Merge pull request #123 from ForStack/ci/add-legacy-distros`)
- Package: `hesai_ros_driver` 1.5.0 (`package.xml:3-4`); driver version 2.0.12 (`CMakeLists.txt:8-10`)
- Vendor SDK: submodule `src/driver/HesaiLidar_SDK_2.0`, pinned at 357ff14c0b4486d21ac0de0b218e34546276cacb (`git submodule status`: `v2.0.11-18-g357ff14`)
- Clone: `.upstream/hesai_lidar` (with submodules; read-only after the clone)
- ROS 1 side only: the same master also builds on ROS 2 (`CMakeLists.txt:63-112`).

## Files taken

Copied byte for byte (`cmp` equal):

| Upstream | Port |
|---|---|
| `msg/UdpPacket.msg`, `msg/UdpFrame.msg`, `msg/LossPacket.msg`, `msg/Ptp.msg`, `msg/Firetime.msg` | `msg/` |
| `Version.h.in` | `Version.h.in` |
| `LICENSE` | `LICENSE` |
| `src/driver/HesaiLidar_SDK_2.0/correction/angle_correction/PandarXT_Angle Correction File.csv` (33 lines) | `test/data/PandarXT_Angle_Correction_File.csv` (name without spaces) |
| `src/driver/HesaiLidar_SDK_2.0/correction/firetime_correction/PandarXT_Firetime Correction File.csv` (355 bytes) | `test/data/PandarXT_Firetime_Correction_File.csv` |

Ported (derived files keep the upstream licence header and the upstream expressions, order and comments of the logic; the glue is replaced):

| Upstream (lines) | Port |
|---|---|
| `node/hesai_ros_driver_node.cc` (116), `src/manager/node_manager.h` (59), `src/manager/node_manager.cc` (113), the class of `src/manager/source_driver_ros1.hpp` (426, without `ToRosMsg`) | `src/hesai_ros_driver_node.cpp`: one `hypha::Node` with a bell |
| the `ToRosMsg` overloads of `src/manager/source_driver_ros1.hpp` | `src/to_ros_msg.cpp`, `inc/hesai_lidar/to_ros_msg.h` |
| `src/manager/source_drive_common.hpp` (103, shared with ROS 2, read here because the node's parameters are in it) | `src/read_driver_param.cpp`, `inc/hesai_lidar/read_driver_param.h` |

The point cloud's `ToRosMsg` is split, marked `hypha port:`, into `CloudHead` (the fields, the log line and the stamp) and `WriteCloudPoints` (the points); `ToRosMsg` is the two over a message, as before. The SDK reuses its frame once the callback returns, so `onPointCloud` converts the cloud into a message on the SDK's thread (the one copy of the SDK's points) and hands it over like every other kind; the step copies its points into the slot of the `points` output (`Output::sendInPlace`, the second copy; a slot that is not free sends the message as it is). A node has one thread that calls hypha, the step: it sends at most one cloud and one frame of packets, and sixteen of every other kind, for each step, and the bell rings again for the rest. The bytes on the bus are the same.

The node ends at the end of a pcap as before, but the check is a step: the bell has a silence limit of `pcap_end_wait_s`, and the fallback step that it runs asks the SDK whether the pcap has ended.

New, with no upstream counterpart: `config/hesai_lidar.toml`, `launch/hesai_lidar_units.toml`, `CMakeLists.txt`, and everything in `test/`. The SDK's threads hand their messages to the step through `hypha::Handover` (`handover_depth` messages of each kind), which rings the bell of the node.

Not taken, out of scope or replaced: `src/utility/yaml_reader.hpp` (YAML, replaced by TOML), `config/config.yaml` (its values are in `config/hesai_lidar.toml`), `launch/start.launch` (replaced by `launch/hesai_lidar_units.toml`; its one parameter `config_path` is the argument of `runNode`), `rviz/`, `package.xml`, `CMakeLists.txt` (catkin), `README.md`, `change notes.md`, the ROS 2 files (`src/manager/source_driver_ros2.hpp`, `msg/msg_ros2/`, `launch/*.py`, `node/hesai_ros_driver_node.cu`), and the SDK's own sample programs (`test/test.cc`, `test/multi_test.cc`, `tool/`, `tool_ptc/`: not built, `DISENABLE_TEST_CC`).

Upstream has no unit tests: `grep -rln 'gtest\|rostest\|add_rostest' .upstream/hesai_lidar --include='CMakeLists.txt' --include='*.cc' --include='*.cpp'` prints no file (the SDK's two sample programs are not tests).

## Licence, as the source states it

- `LICENSE:1-4`: "Copyright (C) 2023 Hesai Technology Co., Ltd." with the Modified BSD text.
- `package.xml:7`: `<license>BSD</license>`.
- Headers of the node, the manager and the source driver: "Modified BSD License", the same text. The ported files keep it.
- The SDK `LICENSE` is the same Modified BSD text; the SDK headers and sources carry the same header.
- **They do not all agree.** `Version.h.in:3-14` carries the Apache License 2.0 header ("Copyright [2022] [Hesai Technology Co., Ltd]"). The port copies that file unchanged (it generates `Version.h`) and keeps its header.

## The vendor SDK in the port

The SDK is third-party code, built unchanged by `add_subdirectory(<SDK dir> sdk SYSTEM)` in `CMakeLists.txt`, as the static libraries its own CMake defines (`log_lib`, `platutils_lib`, `source_lib`, `ptcClient_lib`, `serialClient_lib`; `udpParser_lib`, `lidar_lib` and `hesai_sdk_lib` are interface libraries of headers). The path is the cache variable `HESAI_SDK_DIR`, by default `../../.upstream/hesai_lidar/src/driver/HesaiLidar_SDK_2.0` from the port. `compare/hypha/build-port.sh` copies `.upstream/<port>` (no git data) beside the port when it exists, which is how the container build finds it. The SDK is not vendored into `ports/hesai_lidar`.

Options: `DISENABLE_TEST_CC=ON`, nothing else changed. `WITH_PTCS_USE` stays ON: the builder image has OpenSSL (3.5.5), which `find_package(OpenSSL)` finds, so the PTC client keeps its TLS mode. No package was installed into the image and no Dockerfile was needed. `FIND_CUDA` is off (the CPU parser; the SDK logs `cpu version, not support for gpu`). The SDK compiles as C++17 (its own `CMAKE_CXX_STANDARD`); the node includes its headers in C++23 without a warning or an error.

Build environment: `ghcr.io/sdig-vit-petrik/hypha-builder:7e0b6c31bec7-arm64` (GCC 15.2.0, CMake 4.2.3, Python 3.14.4, OpenSSL 3.5.5), Hypha `e92bcf76a345`. `scripts/in-container.sh hesai_lidar` builds and tests the port there.

### On macOS arm64: `macos.patch`

The SDK at 357ff14 does not build on macOS as it is: `ptcClient_lib`: `libhesai/PtcParser/include/ptc_1_0_parser.h:84-87`, `use of undeclared identifier 'htobe32'`; `libhesai/PtcClient/include/lidar_communication_header.h` and `libhesai/Lidar/lidar.h` include glibc's `<endian.h>`, which macOS does not have; `source_lib` (and so `serialClient_lib`): `libhesai/Source/src/serial_source.cc:154`, `TCGETS2`; `:168`, `CBAUD`; `:178`, `TCSETS2` (Linux's `termios2`).

`macos.patch` (applied by `scripts/fetch-vendor.sh` to the fetched SDK) adds `__APPLE__` branches only, so the Linux build is the same code: the byte swaps of `<libkern/OSByteOrder.h>` in place of `htobe32`, `htobe16`, `be16toh` and `be32toh`; no `<endian.h>` in `lidar.h`, which uses none of them; and in `SerialSource::Open` the same settings with `termios` (`tcgetattr`, `tcsetattr`) and the speed, which need not be a standard one, with `IOSSIOSPEED`. The tests (pcap sources) pass on macOS; the serial path compiles there but was not run on a device.

### What the SDK does that the port had to work around or report (vendor behaviour, not Hypha findings)

- `Lidar::Init` takes the first packet of the source only to find the lidar model (`lidar.h:261-271`: `GetOnePacket`, then `DecodePacket` while no parser exists) and never decodes it into a frame. The first cloud of a pcap therefore has one packet less (249 of 250 for the synthetic capture).
- `Lidar::Init` sets `init_running = true` as one of its first statements (`lidar.h:163`). A `StopInit()` that comes before the init thread has run is lost, and `HesaiLidarSdk::Start()` (`hesai_lidar_sdk.hpp:203-214`) never returns for a source that sends nothing. The node's destructor repeats `StopInit()` until `Start()` has returned (seen under CPU load: `ALiveSource...` test hung 10 s, then passed 15 of 15 after the change).
- `HesaiLidarSdk::~HesaiLidarSdk` calls `Stop()`, which has the same lost stop (`lidar_ptr_->StopInit()`, `init_thread_ptr_->join()`); it is safe in the node only because `Start()` has returned first.
- Looping a pcap (`pcap_play_in_loop`) restarts the sequence numbers: the SDK's loss counter then prints `pkt loss freq: 4294965796/1249` (an unsigned underflow) at each wrap, and the play-rate sleep (`udp_parser.h:487`) does not sleep for the one frame after the wrap, so a looped 100-frame capture plays one frame in 100 at once (`topic hz` of the looped capture shows intervals of 7 ms among the 100 ms ones).
- `PcapSource` and the pcap rate: with `pcap_play_synchronization = true` the SDK sleeps once per frame on the `Run` thread (`udp_parser.h:477-492`), so the 250 packets of a frame come out of the SDK in one burst.
- The fault-message callback (`RegRecvCallback(const std::function<void(const FaultMessageInfo&)>&)`) exists in the SDK; the ROS 1 driver never registers it, so the port does not either.
- `source_type` 3 (`DATA_FROM_ROS_PACKET`) feeds the SDK's `origin_packets_buffer_` from a ROS callback and sleeps 10 ms while it is full (`source_driver_ros1.hpp:402`). It is not ported (report, Decisions).
