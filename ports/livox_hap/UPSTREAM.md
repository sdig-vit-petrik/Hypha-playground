# Upstream: livox_hap

The Livox HAP lidar. The owner requires the HAP, which only the second-generation driver covers:
`livox_ros_driver2`, on top of the vendor SDK `Livox-SDK2`.
The first-generation `livox_ros_driver` (Livox-SDK v1) does not know the HAP.

## The three clones

All in `.upstream/livox_hap/` (read-only after the clone).

| Clone | URL | Branch | Commit | Version |
|---|---|---|---|---|
| `livox_ros_driver2` | https://github.com/Livox-SDK/livox_ros_driver2.git | master | `21445540f0d100dc86a7e6df312dd70bbdb4afdf` (2026-09-21, "Support Mid360L Lidar") | 1.2.8 (`src/include/livox_ros_driver2.h`, `CHANGELOG.md`; `package_ROS1.xml` says 1.0.0) |
| `Livox-SDK2` | https://github.com/Livox-SDK/Livox-SDK2.git | master | `c0796f04c143143899c87a773d9f6b7136453c0b` (2026-09-21, "Support Mid-360l LiDAR, add IMU range, high ESC speed, PCL freq configuration, and query keys") | 1.5.2 (`include/livox_lidar_def.h:12-14`) |
| `Livox-SDK2.wiki` | https://github.com/Livox-SDK/Livox-SDK2.wiki.git | master | `691252d964295d333a2df8fcd0b33432e5498846` (2024-02-18) | the HAP protocol, v1.4.8 |

The wiki is the repository's protocol document: the SDK2 `README.md` (section 1) links to its two HAP pages, and
they are not in the SDK2 tree. The simulated HAP is written from `Livox-SDK-Communication-Protocol-HAP(English).md`
and from `sdk_core/` (what is cited in `test/lidar_simulator.cpp`). The wiki's point rate (452 kHz, 96 points a
packet, 200 Hz IMU) is the only statement of the rate: neither the driver tree nor the SDK2 tree has one
(`grep -rniE "points/s|point rate|452" --include='*.md' --include='*.h'` over both prints only the 10 Hz
publish frequency of the launch files and the enums of the frame rate).

## The ROS 1 side of the driver tree

`livox_ros_driver2` serves ROS 1 and ROS 2 from one tree and one `src/` (`CMakeLists.txt:2` opens
`if(ROS_EDITION STREQUAL "ROS1")`; `build.sh` copies `package_ROS1.xml` or `package_ROS2.xml` to `package.xml`;
`src/include/ros_headers.h` picks `ros1_headers.h` or `ros2_headers.h`). The port takes the ROS 1 side: the
`#ifdef BUILDING_ROS1` blocks and the files they share. Not taken: the `BUILDING_ROS2` blocks of every file,
`src/include/ros2_headers.h`, `package_ROS2.xml`, `launch_ROS2/`, `config/display_point_cloud_ROS2.rviz`, `msg/`
of ROS 2 (the `.msg` files are shared), and the `rosbag` output of the ROS 1 side (`Lddc::CreateBagFile`,
`enable_lidar_bag`, `enable_imu_bag`, `output_data_type`: `hypha record` replaces it).

## Files taken

Copied byte for byte (`cmp` equal):

| Upstream | Port |
|---|---|
| `msg/CustomMsg.msg`, `msg/CustomPoint.msg` | `msg/` |
| `LICENSE.txt` | `LICENSE` |

Ported (derived files keep the upstream licence header and the upstream expressions, order and comments of the
logic; the glue is replaced). The lines are `wc -l` of the upstream file:

| Upstream | Port |
|---|---|
| `src/livox_ros_driver2.cpp` (235), `src/driver_node.cpp` (46), `src/driver_node.h` (77), `src/lds.cpp` (200), `src/lds.h` (83), `src/lds_lidar.cpp` (214), `src/lds_lidar.h` (94), `src/comm/semaphore.cpp` (41), `.h` (51), `src/comm/ldq.cpp` (150), `.h` (66), `src/comm/lidar_imu_data_queue.cpp` (69), `.h` (77), `src/comm/cache_index.cpp` (121), `.h` (54): the node, its threads, the data source and its queues | `src/livox_hap_node.cpp`: one `hypha::Node` with a bell, the SDK's callbacks |
| `src/comm/pub_handler.cpp` (511), `.h` (137), `src/comm/comm.h` (304), `comm.cpp` (70): the point conversion, the extrinsic and the framing, `LidarPubHandler` and the callback of `PubHandler` | `src/lidar_pub_handler.cpp`, `inc/livox_hap/lidar_pub_handler.h` |
| `src/lddc.cpp` (703), `src/lddc.h` (163): the messages and their publishers | `src/to_ros_msg.cpp`, `inc/livox_hap/to_ros_msg.h`; the publishers are three `Output` ports |
| `src/call_back/livox_lidar_callback.cpp` (337), `.h` (69), `lidar_common_callback.cpp` (73), `.h` (40): the commands that bring the lidar up | `src/lidar_bring_up.cpp`, `inc/livox_hap/lidar_bring_up.h` |
| `src/parse_cfg_file/parse_cfg_file.cpp` (67), `.h` (52), `parse_livox_lidar_cfg.cpp` (156), `.h` (57), `config/HAP_config.json` | `src/driver_config.cpp`, `inc/livox_hap/driver_config.h`, `config/livox_hap.toml` |

The `PointCloud2` conversion is split, marked `hypha port:`, into `PointCloud2Head` and `WritePointCloud2Points`, so that `SendPointCloud2` writes the points once, in the step, into the slot of the output (`Output::sendInPlace`); `ToPointCloud2` is the two over a message, as before, and a slot that is not free sends the same bytes as a message. The bytes on the bus are the same. The frame itself is assembled in the step: the SDK's thread queues the raw packets (`Handover`, which has no wait any more: the thread rings the bell), and the step makes the frames from them (`LidarPubHandler`) and writes the cloud of a frame straight into the slot. A step ends at its first frame (and at 64 IMU samples, the most that an output may send in a step), and the bell rings again for what is left. A frame above `max_points_per_frame` is not sent: the node logs `points not sent: TooLarge` and runs on (an output refuses it by failing the step).

The upstream files in scope are these 29, 4,317 lines.

What the port leaves out of the logic files, and why (the HAP only):

- `PubHandler`'s second thread and queue (`RawDataProcess`, `raw_packet_queue_`), `Lds`' frame queue and semaphores,
  the 3 s sleep of the two poll threads and the IMU queue: the node's step does what they did, behind one hand-over.
- `ProcessSphericalPoint`, `ProcessDoubleEchoPoint` and the data types 3 and 0x11: the HAP sends the data types 1 and 2 only (wiki 2.3).
- The line count by lidar type (`line_num` of `kLineNumberMid360` and the default): the HAP's is 6.
- `extrinsic_enable`, always false in the callback upstream: its branch was never taken.
- Several lidars (`kMaxSourceLidar`, `multi_topic`, `CacheIndex`): one node is one lidar (guide section 3, Step 8).
- `xfer_format` 2, `pcl::PointCloud<pcl::PointXYZI>` (`PublishPclMsg`): it needs PCL and `pcl_ros`, and ROS 1 only. Not ported.
- `data_src` 1 and 2 (`kSourceRawHub`, `kSourceLvxFile`): upstream refuses them too (`livox_ros_driver2.cpp:105`).
- `dual_emit_en` of `lidar_configs` and its callback: the HAP protocol has no such key (wiki 4.2); sent to a HAP, the
  lidar refuses it, and upstream treats a refused set command as acknowledged (below).
- `lidar_summary_info.lidar_type` (8, "please don't revise this value"): the one value of the SDK2 path.

New, with no upstream counterpart: `inc/livox_hap/handover.h`, `config/livox_hap.toml`,
`launch/livox_hap_units.toml`, `CMakeLists.txt`, and everything in `test/`.

Not taken, out of scope: every other lidar's special cases (`kLineNumberMid360`, `Mid360CommandHandler` and its siblings are SDK
code), `launch_ROS1/` (replaced by `launch/livox_hap_units.toml`; the launch file's parameters are keys of the TOML file),
`config/*_config.json` of the other models, `config/display_point_cloud_ROS1.rviz`, `package_ROS1.xml`, `CMakeLists.txt` (catkin), `build.sh`, `README.md`.

Upstream has no tests: `grep -rln 'gtest\|rostest\|add_rostest' .upstream/livox_hap/livox_ros_driver2 --include='CMakeLists.txt' --include='*.cpp'` prints no file.

## Licence, as the source states it

- `LICENSE.txt` of the driver: MIT, "portions of the LIVOX's Livox ROS Driver2" (line 1). `package_ROS1.xml`: `<license>MIT</license>`.
  The 33 source headers say "The MIT License (MIT) Copyright (c) 2022 Livox". No disagreement. The ported files keep the header.
- `LICENSE.txt` of the SDK2: MIT, "portions of the LIVOX's Livox SDK2". Source headers: MIT, except two files that
  have no header: `sdk_core/command_handler/parse_lidar_state_info.cpp` and `sdk_core/debug_point_cloud_handler/debug_point_cloud_manager.cpp`.
- The SDK2's `3rdparty/`: `FastCRC` (MIT, `FastCRC.h:1`, `LICENSE.md`), `rapidjson` (`license.txt`), `spdlog` (MIT, `LICENSE`).
- The wiki has no licence file.

## The vendor SDK in the port

The SDK2 is third-party code, built unchanged by `add_subdirectory(<SDK>/sdk_core sdk EXCLUDE_FROM_ALL SYSTEM)` in
`CMakeLists.txt`, as its own static library `livox_lidar_sdk_static` (the shared library and the samples are not built).
The path is the cache variable `LIVOX_SDK_DIR`, by default `../../.upstream/livox_hap/Livox-SDK2` from the port.
`compare/hypha/build-port.sh` copies `.upstream/<port>` (no git data) beside the port when it exists, which is how the
container build finds it. The SDK is not vendored into `ports/livox_hap`.

- **No source change.** One CMake setting: the SDK's `CMakeLists.txt` declares `cmake_minimum_required(VERSION 3.0)` and
  `3.0.0` is below what CMake 4.2 of the builder image accepts. `set(CMAKE_POLICY_VERSION_MINIMUM 3.5)` before
  `add_subdirectory` is the whole of it.
- **No package added; no Dockerfile.** The builder image (`ghcr.io/sdig-vit-petrik/hypha-builder:7e0b6c31bec7-arm64`, GCC 15.2,
  CMake 4.2.3, Python 3.14) has everything: the SDK needs a C++ compiler and pthreads, and bundles `spdlog`, `rapidjson` and `FastCRC`.
  The SDK2's `CMakeLists.txt` also builds its samples; `add_subdirectory` of `sdk_core` leaves them out. The driver's
  PCL and `rapidjson` use are not in the port.
- It compiles in the image's default standard (gnu++17) with warnings only (`-Wc++20-compat` of the bundled `fmt`, `rapidjson` pragmas).
- Build environment: Hypha `e92bcf76a345`; `scripts/in-container.sh livox_hap` builds and tests the port there.
- The SDK's `README.md:30-32` lists Linux (Ubuntu 18.04 or later) and Windows; it has kqueue code for macOS (`livox_lidar_cfg.h`).
  On macOS it needs three things, and the port's tests then pass there as on Linux:
  - Its `-Werror` under Clang undone: `-Wno-error` on `livox_lidar_sdk_static` in the port's `CMakeLists.txt` (Apple clang warns on
    its bundled `rapidjson`, `spdlog` and `FastCRC`).
  - `macos.patch` (applied by `scripts/fetch-vendor.sh`; `__APPLE__` branches only, so Linux builds the same code) to
    `base/network/unix/network_util.cpp`: the detection socket binds to any address in place of `255.255.255.255`, which macOS
    refuses (Linux receives broadcasts on a socket bound to the broadcast address, BSD on one bound to any address), and each socket
    the SDK asks to share its port also sets `SO_REUSEPORT`, without which BSD does not let two sockets bind one address and port.
  - The simulated lidar of the tests at `127.0.0.1` (it was `127.0.0.2`, which macOS's `lo0` does not have), its sockets with
    `SO_REUSEPORT` too, and its pacing with `sleep_until` in place of Linux's `clock_nanosleep`. The host is then the address of the
    first network interface, which must be up: the test says so when it is not.

### What the SDK does that the port had to know (vendor behaviour, not Hypha findings)

- **It reads its network configuration from a JSON file only**: `LivoxLidarSdkInit(const char* path, ...)` (`livox_lidar_api.h`);
  the other overload is for the Livox Viewer (`DeviceManager::Init(host_ip, ...)` dereferences `sdk_framework_cfg_ptr_`, which that
  path leaves null). The node renders the network parameters of its TOML file (`toSdkConfig`) into a file in the temporary directory,
  and the SDK has read it when `LivoxLidarSdkInit` returns, so the node removes it then. The JSON's `host_net_info` has more keys
  than the SDK reads: `ParseHostNetInfo` (`parse_cfg_file.cpp`) reads `cmd_data_ip` (or `host_ip`), `multicast_ip` and the five ports;
  `push_msg_ip`, `point_data_ip`, `imu_data_ip` and `log_data_ip` of the sample are read by nothing. The TOML file does not carry them.
- **A serial number of 16 characters overflows its own buffer.** `DetectionData::sn` is `char[16]` with no room for the terminator, and
  `GeneralCommandHandler::LivoxLidarInfoChange` does `strcpy(lidar_info.sn, device_info.sn.c_str())` into `LivoxLidarInfo::sn`, also
  `char[16]`: the process aborted with `*** buffer overflow detected ***` when the first version of the simulator answered with the
  16 character serial number `HAPSIMULATOR0001`, and ran on after it was cut to 15 characters (`HAPSIM000000001`, as long as a Livox
  serial number). The `strcpy` is the cause by reading, not by a debugger. Not worked around.
- **An acknowledgement is a success whatever it says.** `HapCommandHandler::OnCommandAck` (`hap_command_handler.cpp:72-84`) calls a
  command's callback with `kLivoxLidarStatusSuccess` for every acknowledgement that has data; the `ret_code` is in the response.
  The driver's callbacks (`livox_lidar_callback.cpp`) test the status only, so a lidar that refuses a setting is treated as having
  accepted it, and its bit is cleared; the port keeps that. Upstream's `else` branches print `response->ret_code`, though `response`
  is null for the send-failed status: the port prints the status.
- **The IMU switch is never repeated.** `EnableLivoxLidarImuDataCallback` returns when `response == nullptr`, which is what a timeout gives, before
  its branch that repeats the command. The port keeps it.
- **The work-mode callback sleeps one second on the SDK's command thread** before repeating a failed command (`livox_lidar_callback.cpp:115-124`).
  Kept.
- **Frames wait for the poll thread's three seconds upstream** (`DriverNode::PointCloudDataPollThread` sleeps 3 s, and `Lds` queues up to
  16 frames meanwhile, which are published late, with their old stamps). The port publishes a frame only once the lidar is sampling, and a
  frame cut earlier is dropped.
- **Packets are trusted.** `OnLivoxLidarPointCloudCallback` divides by `data->dot_num` and reads `data->length - 36` bytes, and the loops of
  `LidarPubHandler` read `point_num` points, whatever the packet holds. The port drops a packet with no point, one shorter than its header,
  and one with fewer bytes than its points (`ToRawPacket`, `HoldsAllPoints`), as three changes beyond the guide's section 5.
- **`Uninit` leaves the SDK's IO threads running.** `LivoxLidarSdkUninit` removes the sockets and joins the detection thread; the
  three `IOThread`s of the `DeviceManager` are joined by its destructor, which is a static one (`io_thread.cpp`, `device_manager.cpp:896`).
  The node calls `LivoxLidarSdkUninit` in its destructor, so that nothing is handed over or rung any more.
