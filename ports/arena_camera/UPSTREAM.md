# Upstream: arena_camera

- URL: https://github.com/lucidvisionlabs/arena_camera_ros.git (LUCID Vision Labs' own driver, a fork of Magazino's `pylon_camera`)
- Tag: `v1.5`, the newest tag
- Commit: 4b2b6812d0c273ff606e9404d23344bf293a00c9 (2021-05-19, "Update ros_and_workspace_setup.sh")
- Package: `arena_camera` 0.0.0 (`catkin_ws/src/arena_camera/package.xml:3`), with `camera_control_msgs` (services and actions) beside it
- Clones: `.upstream/vet/arena_camera_ros` (full, from the vetting, at `master`), and `.upstream/arena_camera_ros`, a clean tree of `v1.5` made with `git archive v1.5` (no git data). Read-only.
- Master (3876907) differs from `v1.5` in 8 code lines of `arena_camera_node.cpp` (two stream settings, `StreamAutoNegotiatePacketSize` and `StreamPacketResendEnable`, and a `frame_id`) and does not compile by reading (`pDevice` is declared nowhere there: `reports/vet-drivers.md`). The port is `v1.5`. The two packet settings matter on GigE: a decision for the owner (`reports/arena_camera.md`).

## Files taken

Copied byte for byte (`cmp` equal):

| Upstream | Port |
|---|---|
| `catkin_ws/src/arena_camera/LICENSE` | `LICENSE` |
| `catkin_ws/src/arena_camera/include/arena_camera/encoding_conversions.h` | `inc/arena_camera/encoding_conversions.h` |
| `catkin_ws/src/camera_control_msgs/srv/{SetBinning,SetROI,SetExposure,SetGain,SetGamma,SetBrightness,SetSleeping}.srv` (BSD, "Copyright (C) 2018, Magazino GmbH", the licence of `catkin_ws/src/camera_control_msgs/LICENSE.rst`, which is the text of `LICENSE`) | `srv/camera_control_msgs/`, generated as package `camera_control_msgs` |
| `sensor_msgs/srv/SetCameraInfo.srv` of ros/common_msgs, `noetic-devel` (092bc23; the file last changed in 91f11e0, 2009; BSD, the service of `camera_info_manager`, which upstream links) | `srv/arena_camera_msgs/SetCameraInfo.srv`, generated as `arena_camera_msgs/SetCameraInfo`: Hypha refuses to generate a package named `sensor_msgs` (`'sensor_msgs' is both the generated package and a dependency`; without `DEPENDS` the `CameraInfo` has no definition) and the SDK ships no `sensor_msgs` service, so the type name differs from ROS's, its definition does not |
| `catkin_ws/inc/image_encodings.h` (Willow Garage, 2009; upstream's replacement of `sensor_msgs/image_encodings.h`, with `CONFIDENCE16`, `COORD3D_ABC16` and `COORD3D_ABCY16` added) | `inc/sensor_msgs/image_encodings.h`, where the unchanged `#include <sensor_msgs/image_encodings.h>` finds it: the SDK of Hypha ships none |

Ported (derived files keep the upstream licence header, and the expressions, order and comments of the logic):

| Upstream (lines) | Port |
|---|---|
| `src/encoding_conversions.cpp` (202) | `src/encoding_conversions.cpp`: one line less, `#include <ros/ros.h>` |
| `src/arena_camera_node.cpp` (1995): `createDevice`, `startGrabbing`, `grabImage`, `setImageEncoding`, the `current*` functions, the `set*` and `set*Value` functions of exposure, gain, gamma and binning, `setBrightness`, `disableAllRunningAutoBrightessFunctions` and `calcCurrentBrightness` | `src/arena_device.cpp`, `inc/arena_camera/arena_device.h`: `ArenaDevice`, the globals `pSystem_`, `pDevice_`, `pImage_` as members |
| `src/arena_camera_node.cpp`: `init`, `initAndRegister`, `spin`, `setupInitialCameraInfo`, the seven `set*Callback` functions, `setSleepingCallback`, `isSleeping`, and `CameraInfoManager::setCameraInfoService` of `camera_info_manager` (ros-perception/image_common); `src/main.cpp` (67) | `src/arena_camera_node.cpp`, `inc/arena_camera/arena_camera_node.h` (`ArenaCameraNode`, one `hypha::Node` with a bell, `run` is the loop of `main`), `src/camera_info.cpp`, `src/main.cpp` |
| `src/arena_camera_parameter.cpp` (493), `include/arena_camera/arena_camera_parameter.h` (335) | `src/camera_parameter.cpp`, `inc/arena_camera/camera_parameter.h` |

New, with no upstream counterpart: the reader of `camera_info_url` and the writer of the camera info file in `src/camera_info.cpp`, `cmake/ArenaSdk.cmake`, `CMakeLists.txt`, `config/arena_camera.toml`, `launch/arena_camera_units.toml`, and everything in `test/`. The worker's sleeps end at the node's stop (`hypha::sleepFor`).

Not taken, with the reason:

- `GetCamProperties.srv` and `SetBool.srv` of `camera_control_msgs/`, and the `actionlib` actions beside them: upstream's node advertises no `GetCamProperties` service (nothing serves it), and `SetBool` is `std_srvs/SetBool`;
- the two `actionlib` actions `grab_images_raw` and `grab_images_rect` (guide section 7);
- from the brightness search: `setupSamplingIndices`, `genSamplingIndicesRec` and `brightness_exp_lut_` (the table of exposures that only a reached brightness would fill, and none is ever reached), and the parameters `brightness`, `brightness_continuous`, `auto_exposure_upper_limit` and `downsampling_factor_exposure_search`; `currentROI` (never called);
- the rectification path and `image_rect` (`cv_bridge`, `image_geometry`, OpenCV), the rest of `camera_info_manager` (the URL schemes `file://`, `package://` and the default under `ROS_HOME`: `camera_info_url` is a path), `image_transport`, `diagnostic_updater` (the empty `camera_availability` and the calibration check);
- `arena_camera.cpp`, `arena_camera.h`, `internal/arena_camera.h` (the base class left over from the Pylon driver; the node never constructs it), `write_device_user_id_to_camera.cpp` (a second executable that writes a `DeviceUserID`), `scripts/`, `launch/`, `config/default.yaml` (its values are in `config/arena_camera.toml`), `rosdep/`, `package.xml`, `CMakeLists.txt` (catkin);
- the parameters `gige/mtu_size`, `gige/inter_pkg_delay`, `shutter_mode`, `auto_flash`, `auto_flash_line_2`, `auto_flash_line_3`: read upstream and used by nothing (`shutter_mode` is only logged).

Upstream has no tests (`CMakeLists.txt` says they live in another package, which is not in the repository).

## Licence, as the source states it

- `arena_camera/LICENSE`: BSD 3-clause, "Copyright (C) 2018, Magazino GmbH". No root `LICENSE`.
- `package.xml:21`: `<license>BSD</license>`, while its description (`:5`) says "Proprietary Package for Lucid Cameras".
- Every source and header of the node (11 files) carries "Software License Agreement (BSD License) Copyright (C) 2016, Magazino GmbH". The derived files of the port keep it.
- `catkin_ws/inc/image_encodings.h`: BSD, "Copyright (c) 2009, Willow Garage, Inc.".
- No LUCID copyright notice appears in any source of the driver: LUCID's own additions carry no licence of their own.
- They disagree on the year (2016, 2018) and `package.xml` calls the package proprietary. The port copies what the files say.

## The Arena SDK: not available

The Arena SDK is proprietary, its download needs an account, and none was created and no licence accepted. **Nothing in this port has run against the real SDK or a real camera.**

- The sources call the Arena API as upstream does: `#include <ArenaApi.h>`, `<GenApi/GenApi.h>`, `<GenApiCustom.h>`; `Arena::OpenSystem`, `CloseSystem`, `ISystem::UpdateDevices`, `GetDevices`, `CreateDevice`, `DestroyDevice`, `DeviceInfo::UserDefinedName`, `IDevice::IsConnected`, `StartStream`, `GetImage`, `RequeueBuffer`, `GetNodeMap`, `GetTLStreamNodeMap`, `IImage::GetData`, `GetWidth`, `GetHeight`, `GetBitsPerPixel`, `Arena::GetNodeValue<T>`, `SetNodeValue<T>`, `ExecuteNode`, `GenICam::gcstring`, `GenICam::GenericException`, `GenICam::TimeoutException`, and GenApi's `CFloatPtr`, `CIntegerPtr`, `CBooleanPtr`, `CStringPtr`, `CEnumerationPtr`, `IsReadable`, `IsWritable`. The call sites are upstream's; where the port changed one, the list of logic edits below says so.
- `-DARENA_SDK_ROOT=<Arena SDK>` builds and links against the SDK, as upstream's `cmake/Findarena_sdk.cmake` does (`cmake/ArenaSdk.cmake` is that file's layouts and libraries for a root the caller names). It has never run.
- Without it, `test/fake_arena/` is the Arena API behind the same include paths: headers written from the call sites above (the vendored copies of the SDK's headers in `origin/cli_setup` of the upstream repository were read for the signatures, to learn which exceptions and which interfaces exist, and nothing of them was copied: they carry "Copyright (c) 2018, Lucid Vision Labs", a disclaimer and no grant), and a simulated camera (`fake_arena.h` says what it does). A build with the double is a test build and installs no node.
- What the double decided, where the real SDK may differ (listed again in the report): the image format is locked while the stream runs but the trigger is not; an enumeration node is also an `IString`, so `CStringPtr pTriggerMode = GetNode("TriggerMode")` is not null; `GetImage` throws `GenICam::TimeoutException` on a timeout and a plain `GenericException` on a removed device; `TriggerArmed` is true again one frame period after a trigger; `ExposureTime` is writable only with `ExposureAuto` off and `Gamma` only with `GammaEnable` on.

## The logic edits

Each is a change to a kept line or a kept function beyond the token edits of the guide's section 5; the report explains each.

1. The 5000 ms of `GetImage(5000)` is sliced in 100 ms (`ArenaDevice::getImage`), so that a stop request is seen at once. A timeout of a slice goes on until the grab timeout (`grab_timeout_ms`, 5000 by default) or the stop; then it is upstream's timeout.
2. The busy loop `do { armed = GetNodeValue<bool>("TriggerArmed") } while (!armed)` ends at a stop request (`waitUntilTriggerArmed`), as does every retry loop of the setters.
3. The retry loops of `setExposure`, `setGain`, `setGamma`, `setBinningX`, `setBinningY` (`ros::Rate r(10.0)` until a timeout) are one function, `retry`. The binning setters no longer write the camera info of `camera_info_manager` when they give up.
4. A parameter out of its range stops the node (exit 78); upstream reset it to the default (`frame_rate`, `exposure`, `gain`, `binning_x`, `binning_y`) or took it (`image_encoding`: an unknown one was an error at the start and the pixel format stayed). `frame_rate = 0` is refused too: upstream built a `ros::Rate(0)`.
5. The table of eight cases of `exposure_auto` and `gain_auto` is one rule with the same results (a given value turns its auto mode off).
6. The first image of `startGrabbing` is no longer copied into the message (upstream copied `height * step` bytes before it set `height` and `step`: zero bytes).
7. In the frame rate branches, the `==` branch that the `>=` branch before it hides, and the read of `currentFrameRate` that nothing used, are gone.
8. `createDevice` closes the system when no device matches the `device_user_id` (upstream left it open and opened another one at the next try).
9. `setImageEncoding`: an encoding with no GenICam pixel format cannot reach it (the parameter refuses it), so its error branch is gone.
10. `initAndRegister` does not sleep 2 s after it found the camera.
11. The CameraInfo of a calibration gets the `frame_id` of the camera (upstream meant to, and did it before the frame id of the image was set: the id stayed empty).
12. A camera that cannot be started ends the node as failed (exit 70, `failRun`); upstream called `ros::shutdown()`.
13. The warning after the binning no longer says the width of the CameraInfo "will be adapted" (it never was); the text of `currentBinningX` says binningX where it said binningY.
14. New: an image larger than `image_max_bytes` ends the node as failed; a frame of a fixed size that every publish would refuse is no case for a log line each frame.
15. `setupInitialCameraInfo` does not set `header.stamp` (every frame overwrites it), and the commented-out `binning_x` lines are gone.
16. New: only the step calls hypha. The worker that owns the camera grabs an image into its own buffer (`ArenaDevice::grabImage(image)`), hands it to the step and rings the bell of the node; the step copies it into the slot of the image output (`Output::sendInPlace`) and sends it with its CameraInfo of the same stamp. That is two copies of the pixels, where the loan of a worker thread made one: a camera whose buffer stays held until the step has copied from it would make one again (Hypha #935). A newer image replaces one the step has not sent. A slot that is not free sends the same bytes as a message. Nobody listens (`wanted_`): the step reads the subscriber count of both outputs and tells the worker, which grabs nothing while both have a counted zero; the bell has a silence limit of 100 ms, so a step runs that reads it when no image comes. The bytes on the bus are the same.
17. New: the services of upstream are request and reply topics (`ports/request_reply`), served by a cycle of their own at 20 Hz (a `ServiceCycle` beside the cycle of the node): a step hands each call to the worker that owns the camera, which runs it between two grabs (`idle` waits for the next frame and answers what comes meanwhile, in place of upstream's `grab_mutex_`), and the next step sends the reply. A call while the camera is not started, was removed or the node ends is refused (`the camera is not ready`) in place of waiting on the mutex. A caller waits for the reply as long as the retry loops of the setters take. `setBinning`, `setExposure`, `setGain` and `setGamma` are the functions of `ArenaDevice` above, with their edits 2 to 3.
18. `set_roi` is `setROI` of upstream: a stub that answers `success = true` and leaves `reached_roi` empty ("TODO: set ROI").
19. `set_sleeping` sets the flag that stops the grabbing (`isSleeping` of `spin`); the camera stays open.
20. `set_brightness` is `setBrightness` of upstream with these edits: `calcCurrentBrightness` takes the mean of every byte, because the mean of a mono8 image that upstream takes over `sampling_indices_` has no index (nothing calls `setupSamplingIndices`) and is 0; `brightness_exp_lut_` and the guess of the exposure from it are gone (it is read only as 0: `is_brightness_reached` is never set, so nothing is ever stored in it); `disableAllRunningAutoBrightessFunctions` reads the node map of the device (upstream's reads a global that no code sets); `reached_brightness` of the answer is the last brightness measured when the search gives up (upstream's stayed 0 there); the timeout is the parameter `exposure_search_timeout` (5 s). Like upstream it never answers true unless the first image is within 1 of the target.
21. `set_camera_info` is the service of `camera_info_manager` (`setCameraInfoService`): the camera info that was sent is the one published from then on (its `frame_id` is the camera's), and is written in the file of `camera_info_url`, in the format that `camera_calibration` writes and `hypha::readCameraInfo` reads back (Hypha has no writer: `src/camera_info.cpp`). It answers `success = false` and says why when there is no `camera_info_url` or the file cannot be written, as the manager does for a calibration it cannot store; the camera info is taken either way. A `camera_info_url` is a path, and the camera info is read with `hypha::readCameraInfo` (Hypha #288) in place of `camera_info_manager::loadCameraInfo`: a file that is not there yet leaves the camera uncalibrated (a warning, as the manager gave), a file that is not a calibration stops the node (exit 78).
