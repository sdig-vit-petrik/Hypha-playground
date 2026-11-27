# arena_camera: port report

Upstream: `arena_camera_ros` tag `v1.5` `4b2b681`, LUCID Vision Labs' ROS 1 driver (`ports/arena_camera/UPSTREAM.md`).
Hypha: `43e16a86d4d2` (`HYPHA_COMMIT`, `hypha 0.3.0` in the manifest), macOS arm64, built natively by `scripts/build.sh arena_camera`.

**Nothing in this port has run against the real Arena SDK or a real camera.** The SDK is proprietary and its download needs an
account: none was created and no licence accepted. The code calls the Arena API as upstream does and builds against a test
double that I wrote from the call sites (`ports/arena_camera/test/fake_arena/`, a simulated camera behind the same include
paths). `-DARENA_SDK_ROOT=<SDK>` builds against the real SDK as upstream's `Findarena_sdk.cmake` does; that branch of the CMake
has never run. Every statement below about the camera is a statement about the double; "What the real SDK may do otherwise"
and "When the SDK arrives" say what that leaves open.

Status: the node is ported and runs on the bus against the double. A clean `scripts/build.sh arena_camera` ends with
`100% tests passed, 0 tests failed out of 30` (52 gtest cases and 14 start-up cases). Dropped, with the reason: the seven
setter services, the two actions, the brightness search, `image_rect` with its rectification, `camera_info_manager`'s
`camera_info_url` and `set_camera_info`, the diagnostics. See "Dropped".

## Decisions

**Target: `hypha::ApplicationNode`, started by `hypha::runNode`.** Rule: guide section 10.1, row "It owns worker threads", and
section 10.6 for the shape (a worker that blocks on a device and owns the publishers). The SDK has no callback, so the node
needs no hand-over class (#233): upstream's main loop `spin(); r.sleep()` is the worker. A rate `CycleNode` with
`rate_hz = frame_rate` would copy `ros::Rate` literally, but its step would block in `GetImage` (guide section 6, "the step must
not block"). `main` is one statement.

**The classes** (the files are small; `wc -l` in "Logic and glue"):

| Where | What |
|---|---|
| `inc/arena_camera/arena_camera_node.h`, `src/arena_camera_node.cpp` | `ArenaCameraNode`: constructor (parameters, calibration, `image_max_bytes`), `setup()` (two publishers), `started()` (the worker), and on the worker `run` (the loop of `main.cpp`), `init`, `waitForCamera` (`initAndRegister`), `spin`, `publish` |
| `inc/arena_camera/arena_device.h`, `src/arena_device.cpp` | `ArenaDevice`: upstream's globals `pSystem_`, `pDevice_`, `pImage_` and the functions that work on them: `open` (`createDevice`), `startGrabbing`, `grabImage`, the setters of exposure, gain, gamma and binning |
| `src/camera_parameter.cpp`, `src/camera_info.cpp` | the parameter reader; the uncalibrated `CameraInfo` (`setupInitialCameraInfo`) and the `[calibration]` table |
| `src/encoding_conversions.cpp` | upstream's, one `#include` less |
| `inc/arena_camera/qos.h`, `stop_sleep.h` | the two service policies; the one sleep that wakes at a stop |

**Threads.** One worker owns the camera and both publishers. `started()` only starts it: waiting for a camera (upstream waits
without end, `initAndRegister`) is in the worker, so the node reports `~/state` and stops while it waits (the finding of
the Hesai report, section 10.6, applied; test `InterruptEndsTheNodeWhileTheCameraSendsNothing`, `ACameraThatIsNotThereIsWaitedForAndInterruptEndsTheWait`).
The destructor requests the stop (`std::stop_token`) and joins; every wait of the worker returns at once on it.

**Upstream items, one line each.**

| ROS 1 item (`arena_camera_node.cpp` unless said) | Became |
|---|---|
| `img_raw_pub_` `image_raw` and the camera info, `image_transport::CameraPublisher`, queue 1 (`:78-79`) | `Publisher<sensor_msgs::Image>` `[ports.outputs.image_raw]` = `~/image_raw`, `Publisher<sensor_msgs::CameraInfo>` `[ports.outputs.camera_info]` = `~/camera_info`; policies `arena_image` and `arena_camera_info` (`qos.h`); the `image_transport` plugin topics (`compressed`, `theora`) do not exist in Hypha |
| `img_rect_pub_` `image_rect` (only with a calibration, `:660`) and its rectification (`cv_bridge`, `image_geometry`, OpenCV) | **dropped**: no OpenCV in the SDK, and rectification is not the node's glue but 30 lines of `PinholeCameraModel`; `[calibration]` still gives the CameraInfo for a rectifying node downstream |
| publish only while someone subscribes (`:734-751`) | `subscriberCount()` of both outputs: no grab for a counted zero (guide section 10.4); test `NothingIsGrabbedWhileNobodyListens` |
| services `set_binning`, `set_roi`, `set_exposure`, `set_gain`, `set_gamma`, `set_brightness`, `set_sleeping` (`:67-73`), `set_camera_info` (`camera_info_manager`) | **dropped**, blocked on #132 (native services) and on the guide, which gives no service pattern for an `ApplicationNode` (map_server finding, #205). The setters they called are kept (`setExposure`, `setGain`, `setGamma`, `setBinningX`, `setBinningY`): `startGrabbing` uses them, and they have tests. Not kept: `setROI` (an empty stub that returns true), `setBrightness` (cannot succeed, below), `setSleeping` (nothing else sets the flag) |
| actions `grab_images_raw`, `grab_images_rect` (`actionlib`, `:81-82`) | **dropped**: guide section 7, `actionlib` has no equivalent |
| `diagnostics_updater_`, a 2 s `ros::Timer`, tasks `camera_availability` (empty body) and `intrinsic_calibration` (`:91-113`) | **dropped**: the first does nothing, the second reports whether a calibration exists, which the node logs once at start (`Camera is calibrated`). A camera that is missing has nowhere to be reported (#121, finding 6) |
| main thread `ros::Rate r(frame_rate); while (ros::ok()) { spin(); r.sleep(); }`, `ros::spin` on a `boost::thread` (`main.cpp:51-62`) | the worker `run`: `spin` then a sleep to the next period that wakes at a stop; the spinner thread served the services and the timer, and is gone with them |
| `ros::ok()` in the retry loops, in `initAndRegister` | the `std::stop_token` |
| `ros::shutdown()` on a failed `init()` (`:140,147`) | `failRun`, exit 70 |
| `ros::Time::now()` after the grab (`grabImage`, `:792`) | `hypha::toRosTime(hypha::now())` at the same place of `ArenaDevice::grabImage`, after the copy and before `RequeueBuffer`. No device timestamp (`IImage::GetTimestampNs`) is used, as upstream. Under `HYPHA_USE_SIM_TIME` this is framework time |
| `cam_info->header.stamp = img_raw_msg_.header.stamp` (`:750`) | `info_.header.stamp = image_.header.stamp`: the two outputs carry one stamp (tests `ImageAndCameraInfoArriveWithEqualStamps`, `ASubscriberReceivesImageAndCameraInfoWithEqualStamps`) |
| `ros::NodeHandle("~")`, `ros::init`, `argv` | `runNode`; the TOML file is `argv[1]` |
| TF, `dynamic_reconfigure`, other subscribers | none upstream |

## Parameters

Every ROS parameter that the node uses is one TOML key; `readCameraParameter` (`src/camera_parameter.cpp`) reads each with
upstream's default where it had one, and checks it.

| ROS 1 (private namespace) | TOML | Check |
|---|---|---|
| `camera_frame` ("arena_camera") | `camera_frame` | |
| `device_user_id` ("") | `device_user_id` | |
| `frame_rate` (5.0; -1 is the fastest) | `frame_rate` | -1 or above 0. Upstream reset `< 0` and `!= -1` to 5.0 and let 0 through to `ros::Rate(0)` |
| `camera_info_url` | **dropped**, see `[calibration]` | |
| `binning_x`, `binning_y` (given flag) | `binning_x`, `binning_y` optional | 0 to 32; upstream reset others and went on |
| `image_encoding` ("") | `image_encoding` | empty, or one `ros2GenAPI` knows; upstream logged an error and kept the camera's format |
| `gamma` | `gamma` optional | finite |
| `exposure` | `exposure` optional | above 0 and at most 1e7 (µs); upstream reset others |
| `gain` | `gain` optional | 0 to 1; upstream reset others |
| `exposure_auto`, `gain_auto` (true) | same names | a given exposure (gain) turns its auto mode off, whatever the file says (a warning when it says true): the table of eight cases of upstream as one rule, tested with its cases |
| `brightness`, `brightness_continuous`, `exposure_search_timeout`, `auto_exposure_upper_limit`, `downsampling_factor_exposure_search` | **not ported** | read upstream for the brightness search only (`auto_exposure_upper_limit`, `downsampling_factor_exposure_search` not even there) |
| `gige/mtu_size`, `gige/inter_pkg_delay`, `auto_flash`, `auto_flash_line_2`, `auto_flash_line_3` | **not ported** | read and never used (`auto_flash*` only in a `ROS_WARN`) |
| `shutter_mode` | **not ported** | only logged |
| (new) `image_max_bytes` | required | 1 to 1e9: bytes of pixels of the largest image; the publisher's bound is this plus 4096 |
| (new) `grab_timeout_ms` | optional, 5000 | 1 to 600000: the literal of `GetImage(5000)`, now a key so that the grab timeout is testable |
| (new) `[calibration]` | optional table | the fields of the camera info file of ROS: `camera_name`, `image_width`, `image_height`, `distortion_model` and the tables `camera_matrix` (3x3), `distortion_coefficients` (1xN), `rectification_matrix` (3x3), `projection_matrix` (3x4), each with `rows`, `cols`, `data`; a matrix of the wrong size is refused |
| (new) `[node].name`, `[ports.outputs.image_raw]`, `[ports.outputs.camera_info]` | | `arena_camera_node`; `~/image_raw`, `~/camera_info` |

A parameter file written for the ROS node that still sets one of the dropped parameters stops the node at start (unread key,
exit 78): that is the guide's rule, and the file has to lose the line.

## Logic and glue

Method (that of `reports/robot_localization.md`): for each function of upstream and its port, the non-blank lines were
compared with `difflib.SequenceMatcher` on whitespace-stripped lines (script left out of the port). "Same" is an identical
line, "changed" a line replaced, "dropped" an upstream line with no counterpart, "added" a line of the port with none. The
braces on their own line are not counted. `ros2GenAPI` and `genAPI2Ros` are the files of upstream.

| Function (upstream, to port) | Upstream | Same | Changed | Dropped | Added |
|---|---|---|---|---|---|
| `createDevice` to `ArenaDevice::open` | 33 | 20 | 13 | 0 | 2 |
| `currentGamma`, `currentBinningX`, `currentBinningY`, `currentGain`, `currentExposure` (5) | 40 | 20 | 20 | 0 | 0 |
| `currentROSEncoding` | 10 | 7 | 2 | 1 | 0 |
| `setImageEncoding` | 25 | 8 | 8 | 9 | 0 |
| `startGrabbing` | 180 | 50 | 66 | 64 | 1 |
| `grabImage` | 19 | 5 | 9 | 5 | 0 |
| `setBinningXValue`, `setBinningYValue` | 48 | 18 | 28 | 2 | 0 |
| `setBinningX`, `setBinningY` | 45 | 6 | 6 | 33 | 0 |
| `setExposureValue`, `setGainValue`, `setGammaValue` | 74 | 32 | 33 | 9 | 0 |
| `setExposure`, `setGain`, `setGamma` | 65 | 5 | 13 | 47 | 0 |
| `setupInitialCameraInfo` to `uncalibratedCameraInfo` | 78 | 61 | 8 | 9 | 1 |
| `initAndRegister` to `waitForCamera` | 19 | 1 | 14 | 4 | 0 |
| `spin` | 37 | 0 | 12 | 25 | 0 |
| `init` | 22 | 1 | 6 | 15 | 17 |
| `main` to `ArenaCameraNode::run` | 13 | 0 | 13 | 0 | 10 |
| `readFromRosParameterServer` and `validateParameterSet` to `readCameraParameter` and its helpers | 219 | 1 | 44 | 174 | 0 |
| `ros2GenAPI`, `genAPI2Ros` | 102 | 102 | 0 | 0 | 0 |
| **functions together** | **1029** | **337** | **295** | **397** | **31** |

So of the 1029 lines of the functions that have a port, 337 (33 %) are kept unchanged and 295 (29 %) changed; the changed
lines are nearly all one of these:

1. `ROS_WARN_STREAM("..." << x)` to `HYPHA_LOG_WARN("...{}", x)`: the largest group.
2. `pDevice_`, `pImage_` to the members of `ArenaDevice` and `pDevice_->GetNodeMap()` unchanged: the globals became members; the call sites of the SDK are upstream's.
3. `arena_camera_parameter_set_.exposure_given_` and `.exposure_` to `parameter.exposure` (an `std::optional`), `ros::Rate` loops to `retry`, `ros::ok()` to the stop token.
4. `cam_info_msg.K.assign(0.0)` to `.fill(0.0)` (`boost::array` to `std::array`, guide section 5).

Lines that **dropped** are the ROS glue of the parameter reader (`nh.getParam`, `ROS_DEBUG`, the truth-table comments, the
three `ROS_WARN`s of resets), the `camera_info_manager` calls, and the loops of the setters, which are one `retry`.

**Whole functions that are not ported** (non-blank lines of upstream): the seven services, their callbacks, `setUserOutputCB`,
`setAutoflash`, `isSleeping` and the `setROI` stub 63; the two actions and `grabImagesRaw` 154; the brightness search
(`setBrightness`, `setupSamplingIndices`, `genSamplingIndicesRec`, `calcCurrentBrightness`,
`disableAllRunningAutoBrightessFunctions`) 204; rectification and the subscriber counts (`setupRectification`,
`CameraPublisherLocal`, `getNumSubscribers*`) 33; diagnostics 8; constructor, destructor, getters and `currentROI` 65. Not
ported files: the Pylon base class (`arena_camera.cpp` 98, `arena_camera.h` 494, `internal/arena_camera.h` 186),
`write_device_user_id_to_camera.cpp` 96 (a second executable), `arena_camera_parameter.h` 335 and `arena_camera_node.h` 400
(replaced by `camera_parameter.h` 35 and `arena_camera_node.h`/`arena_device.h` 155 lines).

**Why the brightness search is not ported.** `setBrightness` never ends in success: `is_brightness_reached` is set nowhere
(`:1703`, the lines that would set it are commented out `:1754-1762`), `sampling_indices_` is declared and never filled
(`setupSamplingIndices` has no caller, grep), so `calcCurrentBrightness` of a mono image sums nothing and returns 0, and the
`while (ros::ok())` leaves only by timeout or by the fail-safe counter. `brightness`, `brightness_continuous` and its parameters
are read only for it. A port of 204 lines that always returns false would be dead code that looks live.

**What the ROI is.** The task named ROI beside binning, exposure, gain and gamma. Upstream has no ROI: `setROI` (`:1175`) is
`// TODO: set ROI; return true;`, `currentROI()` (`:242`) has no caller, and the CameraInfo's `roi` is zeros. The port keeps the
camera's window as it is: a camera that was given a smaller `Width`/`Height` gives smaller images and a CameraInfo of that
size (test `ACameraThatWasGivenAWindowKeepsIt`).

**Logic edits.** `ports/arena_camera/UPSTREAM.md`, "The logic edits", lists 15, `logic_changed` 91 lines in `METRICS`. The ones
that change behaviour: the 5000 ms of `GetImage` is sliced in 100 ms so that a stop is seen at once; the busy loop on
`TriggerArmed` and the retry loops end at the stop; a parameter out of its range refuses the file (upstream reset it); a
camera that cannot be started fails the run (upstream `ros::shutdown()`); an image above `image_max_bytes` fails the run;
the CameraInfo of a calibration gets the camera's `frame_id` (upstream meant to and set it before the image's frame id existed:
it stayed empty); the system is closed when no `device_user_id` matches (upstream leaked one per try).

**Two upstream defects kept as they are** because they are logic, and reported here:
- `setGainValue` clamps the target, a part of the range in [0, 1], against the camera's range in dB (`GetMin()`, `GetMax()`, 0 to 48 on the double), and only then scales it: a target of 5 passes the clamp and becomes 240 dB, which the camera refuses, and the setter retries for 5 s (test `AGainThatTheCameraRefusesGivesUpWhenStopped`). The parameter reader keeps `gain` in [0, 1], and only the dropped service could reach it.
- The warnings after the binning in `startGrabbing` said that the width of the CameraInfo "will be adapted" so that its `binning_x` stays 1; nothing ever adapts it (the lines that would are commented out in `setBinningX`). The CameraInfo has the size of the camera's window before the binning (`:527`, before `:559`), and its `binning_x`, `binning_y` and `roi` are zero. The text of the warning now says that.

## The test double and what the real SDK may do otherwise

`test/fake_arena/` (1,006 lines: four headers 382, `fake_arena.cpp` 624) is the Arena API behind its include paths
and one simulated camera. Its documented rules (`fake_arena.h`): the image format (`Width`, `Height`, offsets, binning,
`PixelFormat`) is locked while the stream runs; the trigger is not; `ExposureTime` is writable only with `ExposureAuto` Off,
`Gain` likewise, `Gamma` only with `GammaEnable` on, `AcquisitionFrameRate` only with its enable; the camera makes a frame when
`TriggerSoftware` runs, after the exposure time, and is not armed again for one period of its fastest rate; with the trigger
off it makes frames at `AcquisitionFrameRate`; every node write is recorded in order; a "cable pulled" switch (`IsConnected` is
false, no device is listed, `GetImage` throws), a stall (triggers are taken, no frame comes), a disarm (`TriggerArmed` reads
false), and features that can be hidden. Frames carry their counter in their first and last 8 bytes and `(index*31) % 256`
elsewhere. The process-wide camera starts from `ARENA_FAKE_*` environment variables, so the node binary can be given a
size, a format, a missing camera or a stalled one.

What the double decided, and the real SDK may do otherwise (each is an assumption, not a fact about LUCID cameras):

1. **An enumeration node is also an `IString`**: upstream reads `TriggerMode` through `GenApi::CStringPtr` and `IsWritable(pTriggerMode)` guards the whole software trigger (`:406`, `:600`, `grabImage`). If the real GenApi's enumeration node does not implement `IString`, the pointer is null, the trigger is never set and `TriggerSoftware` never runs: the real driver, and this port, would then take the camera's free-running frames. The call sites are upstream's, so the port would do what upstream does.
2. **`TriggerMode` is writable while the stream runs** (the guard above is evaluated after `StartStream` on every frame). With it locked the guard is false and the camera, waiting for a trigger, gives no image.
3. **`GetImage` throws `GenICam::TimeoutException` on a timeout** (the SDK's `THROW_DEFAULT` maps `GC_ERR_TIMEOUT` to it in the vendored header that I read), and a timeout of 100 ms leaves the stream usable. The slicing of the 5000 ms depends on both.
4. **`TriggerArmed` is true again a short time after a trigger.**
5. **`GenICam::GenericException` is a `std::exception`**: `ArenaCameraNode::run` catches `std::exception` to fail the run, and the fake's is one.
6. **A removed camera**: `IsConnected()` becomes false, `GetImage` throws, `DestroyDevice` and `CloseSystem` of the removed device return. Upstream's `spin` relies on the same.
7. **`StartStream()` with its default of 10 buffers** is what the measurement's memory (below) includes: the double allocates ten images of the frame size when the stream starts.
8. An incomplete image (`IImage::IsIncomplete`, `GetSizeFilled`) is not checked, as upstream does not; the copy takes `height * step` bytes from the buffer.

## Large messages (Hypha #241, #255)

**Policies** (`inc/arena_camera/qos.h`, included by every node that touches these types): `arena_image` (1 publisher, 2
subscribers, `maxDepth` 2) for `sensor_msgs/Image`, `arena_camera_info` (1, 4, 2, `initialPayload` 1024) for `CameraInfo`.
The image publisher's bound is `maxPayloadDynamic(image_max_bytes + 4096)`: the serialized message of an `rgb8` 5 MP image is
15,040,565 bytes (`hypha topic bw`), 53 over its pixels, so 4096 is a generous allowance for the header, the frame id and
the encoding. The default policy would reserve 649 slots of the image's size.

**Memory reserved.** Slots = (subscribers + 3 observer) x (`maxDepth` + 2) + 1 history + 2 loans = 5 x 4 + 3 = 23
(`engineering-traps.md`, `qos::pool_samples`; the formula reproduces the 28 slots of `hesai_cloud`). A slot is the bound plus
104 bytes of header. Arithmetic, not read back: no tool prints the pool of a topic.

| Frame | `image_max_bytes` | Slot | 23 slots reserved | Default policy (649 slots) |
|---|---|---|---|---|
| 5 MP mono8 (2448 x 2048) | 5,013,504 | 5,017,704 | 115.4 MB | 3.26 GB |
| 5 MP rgb8 | 15,040,512 | 15,044,712 | 346.0 MB | 9.76 GB |
| 1 MP mono8 (1000 x 1000) | 1,000,000 | 1,004,200 | 23.1 MB | 652 MB |

Only the written slots are resident: the node's measured footprint is in "Performance". A third subscriber needs a policy of
more `subscribers`: a subscriber that the policy does not admit is refused.

**Copies.** The typed API: SDK buffer to `msg.data` (`copyPixels`, `arena_device.cpp`, the one function), `msg.data` to the
slot (`Publisher::publish`). Two copies; a loan (#255) changes `copyPixels` and the `publish` of `ArenaCameraNode::publish`.
The message object is reused, so `data` keeps its capacity.

**15 MB publishes**: an `rgb8` image of 15,040,512 bytes is received, 602 of 602 in 20 s, with the policy above and the node's
bound; the probe prints `bytes=15040512` for the last image, and `hypha topic bw` a mean size of 15,040,565 bytes.

## Decisions for the owner

1. **The setters are not reachable.** Without services (#132) nothing sets exposure, gain, gamma or binning after the start:
   they come from the file. Whether the topic-pair pattern of the map_server port is wanted here is for the owner: it needs a
   `.srv`-like message pair for each with a `request_id`, a hand-over from the run thread to the worker (the worker owns the
   camera and the publishers, #233), and about 250 lines.
2. **Actions dropped**, **`image_rect` and rectification dropped**, **`image_transport` plugins** (`compressed`, `theora`) do not
   exist: a node that wants a rectified or a compressed image subscribes `image_raw` and `camera_info`.
3. **`camera_info_manager`** is replaced by the `[calibration]` table; a ROS camera info YAML has to be converted by hand to it
   (the fields are the same). `set_camera_info` is gone, so a calibration tool can no longer write the file through the node.
4. **A value out of its range refuses the file** (exit 78) where upstream reset it and went on. A parameter file of the ROS
   node that carries a dropped parameter refuses too.
5. **The stamp is the arrival time**, as upstream: `toRosTime(now())` after the grab. The camera's own timestamp
   (`IImage::GetTimestampNs`) is not used; using it needs a clock offset between camera and host and is a new feature.
6. **Master's two GigE stream settings** (`StreamAutoNegotiatePacketSize`, `StreamPacketResendEnable`, `:407-408`, which do not
   compile upstream) are not in v1.5 and not ported. They matter on GigE (packet size, resend); with a real camera they would
   be two optional keys beside `image_max_bytes`.
7. **Policy size** (2 subscribers, depth 2: 23 slots, 346 MB reserved for `rgb8` 5 MP): the first number to change for more
   consumers or for a slow one. ROS 1's queue held one image.
8. **A camera that is not there is waited for without end** (upstream's `initAndRegister`), a camera that cannot be started ends
   the node as failed (70) and a restart policy of the unit starts it again; `hypha launch` `restart = "on-failure"` does that.
9. **One camera is one process** with its own file, `device_user_id` and `[node].name` (guide Step 8); upstream's multi-device
   launch example is two processes too.
10. **`image_max_bytes` has to be set** and is checked against the first image: a frame that does not fit ends the node (70)
    where a too small `maxPayloadDynamic` would refuse every frame with a log line.
11. **The SDK**: its licence and redistribution are not known (UPSTREAM.md); an image of the node built against it must not be
    pushed or shared without reading LUCID's terms.

## Checklist (guide section 9; for an `ApplicationNode` the step, `silence_ms` and verdict items do not apply, section 10)

- [ ] Logic files have no diff except the edits of section 5. **Open**: the files keep the upstream expressions, order and
  comments, and `UPSTREAM.md` lists 15 logic edits (91 lines, `logic_changed`) and the dropped functions.
- [x] No file was reformatted that was only touched: `encoding_conversions.h` is byte for byte, `encoding_conversions.cpp` has one
  line less, `image_encodings.h` is byte for byte. The derived files are new files in the style of the Hypha ports (4 spaces); their
  comments are upstream's where the lines they describe are kept. Comments that went with glue: the `ROS_DEBUG` texts, the
  `exposure_auto` and `gain_auto` tables (the rule is in the comment of `readAuto`), the commented-out lines of upstream (`image_encoding_given_`, `ArenaCamera` calls).
- [x] Every test that existed exists and passes. Upstream has none (`CMakeLists.txt` of the package: "tests in another package");
  the 52 + 14 below are new.
- [ ] The step has tests for usable, stale and never-arrived inputs. Not applicable: no step and no input (section 10). In
  their place: 26 device tests, 9 node tests and 4 process tests on the double, 9 parameter and 4 conversion tests, 14 start-up cases.
- [x] No ROS header, `ros::` name or catkin call remains. Evidence below (`grep` prints nothing).
- [x] Every topic comes from `[ports.outputs.<name>]`; no code fallback: two `advertise("image_raw")`, `advertise("camera_info")`.
- [x] Every tuning value comes from the TOML, checked for range (`ParameterError`, exit 78; 13 cases). Left in the code: the 100 ms
  of the slices and of the setter retries, the 2 s between two looks for a camera, the 15 s of the "keep waiting" warning,
  the 0.5 s after a removed camera, the 2 s and 5 s timeouts of the setters: upstream's literals.
- [x] Every input port has `silence_ms`: not applicable, no input port.
- [x] No input has an age limit besides `silence_ms`: not applicable.
- [x] The response to a missing or stale input is explicit: not applicable. The one input is the camera: a camera that is missing
  is waited for and the node stops at once on request; a grab that times out is logged ("did not get image") and the loop goes on;
  a camera that was removed is closed and waited for, and started again with every setting written again (`ARemovedCameraComesBack`).
- [x] `main` only calls `hypha::runNode`; a second argument stops the node with status 2: `arena_camera_node_startup_secondargument`.
- [x] The logged snapshot shows the expected topics and period. Evidence: `hypha topic echo /arena_camera_node/introspection --count 1`: configuration rows
  `parameter_file`, `camera_frame`, `device_user_id`, `frame_rate` 5, `image_encoding` (default), `exposure_auto` true, `gain_auto` true, `grab_timeout_ms` 5000,
  `image_max_bytes` 5013504, the two port topics; publishers `/arena_camera_node/image_raw` (`sensor_msgs/Image`) and `/arena_camera_node/camera_info` (`sensor_msgs/CameraInfo`),
  `introspection` and `state`; `hypha topic hz` on both: 5.008 Hz at `frame_rate = 5.0`.
- [x] Step 7 was done on the bus; results: 1 start with the TOML (log: "Camera not calibrated", "Framerate is set to: 5.00 Hz", "Startup settings: encoding = 'mono8' ...");
  2 manifest, above; 3 `hypha topic list` shows image_raw, camera_info, introspection, state; 4 and 6 not applicable (no input);
  5 `hz` above (a subscriber must be there: the node grabs only for a counted subscriber, and `hypha topic list` of an unwatched node shows no image topic); 7 the comparison with the
  ROS node: not done (no ROS, no camera); 8 negative start checks: 14 cases of `startup_exit_code.cmake` (missing, malformed, unread key, no `image_max_bytes`, `image_max_bytes` 0, `frame_rate` 0,
  `exposure` 0, `gain` 2, `binning_x` 33, an encoding with no pixel format, `grab_timeout_ms` 0, a camera matrix of 8 numbers, no port table: exit 78; a second argument: exit 2);
  9 SIGINT: exit 0 after 0.137 s (run by hand), and `InterruptEndsTheNodeWhile...` (below 1 s with the camera stalled).
- [x] A `hypha launch` unit and an installed TOML file exist. Evidence: `launch/arena_camera_units.toml`; `cmake --install` put
  `share/hypha-ports/arena_camera/arena_camera.toml` and `arena_camera_units.toml` under the prefix. The node binary is installed only for a build against the real SDK
  (a build against the double installs no node). `hypha launch` itself was not started.
- [x] Every blocker, gap, defect and documentation fault found is reported below; no blocker is open.

Grep: `grep -rnE '#include <ros/|ros::|catkin' ports/arena_camera --include='*.h' --include='*.cpp' --include='*.hpp' --include='CMakeLists.txt'` prints nothing (exit 1).

## Tests

Clean build directory, `scripts/build.sh arena_camera`, `HYPHA_DOMAIN=port_arena_camera`: `100% tests passed, 0 tests failed out of 30`,
`Total Test time (real) = 15.49 sec`. No compiler warning (`-Wall -Wextra -Wpedantic`, `-Wno-sign-compare` for the kept comparisons of
`size_t` with the camera's `int64_t`). A ctest entry runs in a bus domain of its own; the node cases are one entry each (a process reads one parameter file).

| Executable and ctest name | What it shows |
|---|---|
| `arena_camera_encoding_test` (4) | every ROS encoding of the list has its pixel format and back (Mono16 and Confidence16 are both `16UC1`, the 3D formats `16UC3`, `16UC4`); encodings and formats with no counterpart are refused |
| `arena_camera_parameter_test` (9) | the defaults of upstream; every key; the eight cases of `exposure_auto`/`gain_auto`; the limits that are accepted; 17 values that are refused; the `[calibration]` table is the camera info of ROS; a matrix of the wrong size and a missing field are refused |
| `arena_camera_device_test` (26) | open: the first camera, an id or the end of one, a wrong id, no camera (no system or device left open); **the writes of `startGrabbing` in upstream's order** (18 writes with every setting given: pixel format, trigger, rate, exposure auto then exposure, gain, gamma, binning, stream mode, `StartStream`, `TriggerSoftware`), and with none given; a rate above the camera's is limited and written nowhere (-1 too); the stream's encoding, size and step for six pixel formats, and for an encoding asked for; a pixel format with no ROS encoding stops the start; binning shrinks the image and not the CameraInfo; a camera with a window keeps it; exposure, gain, gamma, binning moved to their limits; a camera without gamma gives -1; a streaming camera keeps its binning; images with the frame counter and a stamp between the clock before and after; no trigger feature: free-running grab; a grab timeout after the timeout (0.3 s, within 0.25 s more); a stop ends the wait for an image and the wait for the trigger (each within 0.3 s of the request); a removed camera: no image, closed, found again |
| `arena_camera_node_test_*` (9) | in the process of the test, with a Hypha node beside: image and CameraInfo with equal stamps, the right frame id, size, encoding, step, a CameraInfo of zeros (REP 104), no image missing; the rate is the frame rate (20 Hz: 30 to 42 in 2 s); no grab while nobody listens and then grabs; a calibration is the CameraInfo (frame id of the camera, its size); a camera that sends nothing for a while is waited for (200 ms timeout) and served after; **a removed camera comes back** (closed within 2 s, found again, every setting written again in order); the node stops within 0.5 s with the camera stalled and while it waits for a camera, and leaves no device and no system open; a camera that appears after the start is served |
| `arena_camera_bus_test_*` (4) | the node as a process, 320 x 200 rgb8: 10 images with their CameraInfo with equal stamps, size, step and frame counters, none missing; exit 0 on SIGINT; SIGINT with the camera stalled: exit 0 within 1 s; a camera that is not there is waited for and SIGINT ends it within 1 s; an image above `image_max_bytes`: exit 70 and the message |
| `arena_camera_node_startup_*` (14) | exit 78 for the 13 cases of the checklist, exit 2 for a second argument |

## Performance

Command: `HYPHA_DOMAIN=port_arena_camera ports/arena_camera/test/performance.sh build/arena_camera 20`. The node (the double of the camera in its
process, 30 Hz) runs 20 s with one subscriber, `arena_camera_probe`, which counts the frames by the counter in their pixels. CPU is the
difference of `ps -o cputime` over the window (about 19.7 s, starting 1 s after the subscriber), resident memory `ps -o rss` at most, and
`footprint` (macOS, with compressed memory) at the last second. The time of the copy and of the publish is measured by
`arena_camera_publish_bench`, which does what the node does for a frame (the copy of `copyPixels` and `publish`) at 30 Hz for 20 s to the same
subscriber: the node has no instrumentation, and none was written into it. **The machine is shared and was loaded** (the load
average is printed with each case: 40, 30, 20 one minute before; it fell during the run); every number is preliminary.

| | 5 MP mono8 | 5 MP rgb8 | 1 MP mono8 |
|---|---|---|---|
| frame | 5,013,504 B | 15,040,512 B | 1,000,000 B |
| load average at the start | 40.5 36.5 36.3 | 29.6 34.3 35.5 | 19.6 31.0 34.2 |
| frames received, window | 598 in 20.02 s | 602 in 20.04 s | 602 in 20.04 s |
| **achieved rate** | **29.88 Hz** | **30.03 Hz** | **30.03 Hz** |
| frames the camera made and the subscriber lost; `missingSequences()` | 0; 0 | 0; 0 | 0; 0 |
| grabs without an image (the node's log) | 0 | 0 | 0 |
| **node CPU**, share of one core | 2.6 % | 5.5 % | 1.0 % |
| node memory, resident at most; footprint | 70 MB; 68 MB | 195 MB; 193 MB | 21 MB; 19 MB |
| typed `publish()`, median / p99 / max | 0.44 / 1.6 / 13.6 ms | 1.28 / 2.8 / 3.1 ms | 0.10 / 0.20 / 0.67 ms |
| copy of the SDK buffer into `msg.data`, median / max | 0.13 / 6.1 ms | 0.36 / 2.4 ms | 0.03 / 0.21 ms |
| publish to receive (`now()` at the subscriber minus the stamp), median / p99 / max | 1.5 / 11.7 / 28.7 ms | 2.5 / 3.9 / 9.2 ms | 0.20 / 0.46 / 6.4 ms |
| the bench's frames: sent / refused / lost at the subscriber | 600 / 0 / 0 | 600 / 0 / 0 | 600 / 0 / 0 |

What the numbers are and are not. The node's memory contains the double's ten image buffers (`StartStream()` allocates ten), 50 MB at 5 MP mono8 and 150 MB at
rgb8, and the node's own `image_` (5 or 15 MB): what the node itself holds is the rest, about 13 MB (mono8) and 28 MB (rgb8), including the written slots of the pool.
The publish-to-receive time contains the subscriber's decode of the message into an owning `MessagePtr` (a third copy). The rate is the loop
of the node, paced by the period; the double makes a frame 10 ms after its trigger, so the real camera's exposure and transfer are not in
it. `hypha top` was not run (interactive). The time from "frame in the SDK's buffer" to "published" is the copy and the publish above (sum 0.6 ms at
5 MP mono8, 1.6 ms at rgb8, medians); no Hypha tool gives it for a node (#232, and the instrumentation rule of PORTING.md). At the real link
the numbers change: one gigabit link carries 125 MB/s, 24.9 Hz of 5 MP mono8 at best, so 30 Hz of 5 MP needs another link.

## Findings

```text
[hypha GAP] ugly: a worker that owns a device has no sleep, no rate and no stop that Hypha knows; the stop request is carried by hand through every wait
Node:        inc/arena_camera/stop_sleep.h; src/arena_device.cpp (retry, waitUntilTriggerArmed, getImage); src/arena_camera_node.cpp:run, waitForCamera, spin
ROS 1 use:   `ros::Rate r(frame_rate); while (ros::ok()) { spin(); r.sleep(); }` and `ros::Duration(0.5).sleep()` in the thread that owns the camera
hypha today: ros1-migration-guide.md section 4 has no row for `ros::Rate` or a sleep (grep `Rate` there: no match); section 10.6 gives `std::atomic<bool> stopping_` and says every blocking read takes a timeout that returns to it. features.md section 4, "Rate and the clock sleeps beside Node::timer": `hypha::Rate` and the clock sleeps are gone, `Node::timer` is the one way, and it runs on the run thread, where a camera's blocking `GetImage` must not run.
Impact:      21 lines of `stop_sleep.h` (`condition_variable_any::wait_for(lock, stop_token, ...)`) and a stop check in every wait of the worker: the wait for the camera, the armed trigger, `GetImage` in slices, the retry loop of the five setters, the pacing of the loop. The pacing runs on the host clock, not on Hypha's: under `HYPHA_USE_SIM_TIME` the worker paces on real time while `hypha::now()`, which stamps the frames, is simulated.
Evidence:    `grep -n "ros::Rate\|Rate" docs/ros1-migration-guide.md` prints no row of the map; tests `AStopEndsTheWaitForAnImage`, `AStopEndsTheWaitForTheTriggerToBeArmed`, `TheNodeStopsPromptlyWhileTheCameraSendsNothing` (the destructor returns in under 0.5 s; ctest 0.55 s in all) and, by hand, SIGINT of the running node: exit 0 after 0.137 s.
Proposal:    A guide row for `ros::Rate`/`sleep()` in a worker, and a call `hypha::Node::sleepFor(stop, duration)` (or a stop token the framework owns) that honours simulated time.

[hypha GAP] A configuration fault that the node can only see after start can end it only as exit 70, which a supervisor restarts without end
Node:        src/arena_camera_node.cpp:init (`failRun` for an image above `image_max_bytes`); test `ProcessTest.AnImageAboveTheBoundStopsTheNodeAsFailed`
ROS 1 use:   none (a ROS publisher takes any size). Here the publisher is sized in setup() from a TOML value, and the camera says its frame size only after it is open.
hypha today: application_node.h: `failRun` ends the run as failed with `kExitRuntime` (70), "the unit's restart policy"; 78 only for an exception of the constructor or `setup()`, a refused file or an unread key (guide section 10.2 table).
Impact:      The node checks the first image against `image_max_bytes` and fails the run. With `restart = "on-failure"` (the unit file of the guide) a node whose file is wrong starts, opens the camera, fails and starts again every second. A check that happens at the first frame cannot give the exit code that says "do not restart".
Evidence:    `arena_camera_bus_test_AnImageAboveTheBoundStopsTheNodeAsFailed`: exit 70 and "an image has 307200 bytes, more than image_max_bytes = 1000".
Proposal:    `failRun(reason, kExitConfiguration)`, or a `failConfiguration(reason)`, callable from a worker.

[hypha GAP] No loan on the typed publisher: every frame is copied twice (#255), and the cost is measured here
Node:        src/arena_device.cpp:copyPixels (the copy of the SDK's buffer into `msg.data`) and `ArenaCameraNode::publish` (`Publisher::publish`, which encodes into a slot)
ROS 1 use:   `image_transport` publish of a message the node filled from the SDK's buffer; ROS serializes once more.
hypha today: `hypha/publisher.h` `publish(const M&)` only; the raw layer has a loan (`raw_publisher.h`) and needs a hand-written encoding of the Image wire format, which PORTING.md forbids as a shim.
Impact:      Two copies of 5 MB (mono8), 15 MB (rgb8) per frame: medians 0.13 and 0.44 ms (5 MP mono8), 0.36 and 1.28 ms (5 MP rgb8), 0.03 and 0.10 ms (1 MP mono8); 30 Hz costs the node 2.6 %, 5.5 % and 1.0 % of a core. Not the bottleneck at 30 Hz; at a higher rate or with several cameras a copy of 15 MB per frame is 0.45 GB/s each.
Evidence:    `test/performance.sh` (the table under Performance); the copy is one function, so a loan changes `copyPixels` and one line of `publish`.
Proposal:    `Publisher<M>::loan()` for a message with a variable-size field: a typed view of the slot whose `data` can be resized and filled in place.

[hypha DOCS] Sizing a typed Image: the serialized size has no call, the pool formula is on another page, and no tool prints the reservation
Node:        src/arena_camera_node.cpp:setup (`maxPayloadDynamic(image_max_bytes_ + kImageOverheadBytes)`), inc/arena_camera/qos.h
ROS 1 use:   `advertise<Image>(..., 1)`, no size.
hypha today: cpp-api.md section 4: "Sizing an image or cloud pool is the developer's job (`examples/large_payload`)", which uses raw loans of an invented type; section 7 has an 8 MB image policy; the formula of the pool (`subscribers x (depth + 2) + 1 + loans`, 3 observer slots, 104 bytes a slot) is in engineering-traps.md only. `maxPayloadDynamic` takes the serialized bytes, and no call gives the serialized size of an Image for a pixel count.
Impact:      The node adds an allowance of 4096 bytes to `image_max_bytes` (the real overhead is 53 bytes for frame id `arena_camera` and encoding `rgb8`); the 23-slot, 346 MB reservation of the rgb8 policy is arithmetic, because `hypha topic`, `hypha node` and `hypha top` print no pool size and macOS has no `/dev/shm` to look in.
Evidence:    `hypha topic bw /arena_camera_node/image_raw`: `mean size: 15040565 bytes` for 15,040,512 pixel bytes; `hypha topic --help`: list, echo, hz, bw only.
Proposal:    A worked image sizing in cpp-api.md section 4 (pixels, plus a few dozen bytes, times the slots), the formula beside it, and the reservation in `hypha node info`.

[hypha GAP] sensor_msgs has no image_encodings.h (and no distortion_models.h): an image driver carries a 216-line copy of the ROS header
Node:        inc/sensor_msgs/image_encodings.h (upstream's `catkin_ws/inc/image_encodings.h`, which replaced the ROS header on the machine), used by src/encoding_conversions.cpp
ROS 1 use:   `sensor_msgs::image_encodings::MONO8`, `isMono`, `TYPE_16UC1` ... in every image node; upstream added `CONFIDENCE16`, `COORD3D_ABC16`, `COORD3D_ABCY16` to its own copy.
hypha today: `.sdk/include/sensor_msgs` has the generated messages only (`Image.h`, `CameraInfo.h`, `RegionOfInterest.h`, ...): no `image_encodings.h`, `distortion_models.h` or `fill_image.h`. Guide section 5, row on header-only libraries, tells to copy such a header with its licence.
Impact:      Copied unchanged with its Willow Garage licence (UPSTREAM.md); it must stay out of the include path when Hypha ships the ROS one, or the two differ. Every image port will carry the same copy.
Evidence:    `ls .sdk/include/sensor_msgs`; `cmp` of the copy with upstream's file: equal.
Proposal:    Ship `sensor_msgs/image_encodings.h` and `distortion_models.h` with the generated headers (the names of the constants are ROS's).

[hypha GAP] An application counter has nowhere to go: a camera that is missing, a grab without an image, a frame that was refused (#121)
Node:        src/arena_camera_node.cpp:spin ("Arena camera has been removed", "did not get image")
ROS 1 use:   `diagnostic_updater` with a task per fact (upstream's `camera_availability` has an empty body: ROS had the slot, the Pylon driver never filled it)
hypha today: `~/state` (`NodeState`) carries `callbacks_invoked`, `callback_failures`, `slow_callbacks`, the log counters and the cycle rows; `hypha::metrics()` the `node.*`, `schema.*`, `log.*` counters.
Impact:      Whether the camera is present, how many grabs failed and how many frames were not sent are a log line each; a supervisor or `hypha top` cannot see them. The port drops the two diagnostics tasks.
Evidence:    `hypha topic echo /arena_camera_node/state --count 1`: `state: 0`, `inputs:` empty, `callbacks_invoked: 1`, `cycles:` empty, with the camera open; there is no field for the camera.
Proposal:    As in the Hesai report: `hypha::recordMetric(name, value)` or an application counter row in `NodeState`.

[hypha DOCS] Section 10 has no pattern for a service in an ApplicationNode, so the seven setters of this driver are dropped
Node:        upstream `arena_camera_node.cpp:67-73` (seven `advertiseService`); the setters are kept, their entry points are not
ROS 1 use:   `ros::ServiceServer` that changes a setting of the device the node owns, in a node with a worker thread
hypha today: guide section 4 maps `ros::ServiceServer` to `Arrivals<Srv::Request>` and `Output<Srv::Response>`, which are cycle ports; section 10 (headings 10.1 to 10.10) has no service row; cpp-api.md section 8 gives the request and reply topics with an identifier; the SDK ships no `.srv` (map_server report, #132, #205).
Impact:      Same as in the map_server report. Here the request would arrive on the run thread and the camera belongs to the worker: a hand-over (#233) and a `request_id` message pair for each of seven services would be a service shim, which PORTING.md forbids. The settings are file-only.
Evidence:    `grep -n "^### 10" docs/ros1-migration-guide.md`: no service heading; this port's `ArenaDevice::setExposure` and its tests are the setter without a caller.
Proposal:    Native services (#132), or a section 10 row with the identifier rule and a worker.

[hypha GAP] No camera_info_manager and no calibration file reader: the calibration is a TOML table and 45 lines of reader
Node:        src/camera_info.cpp:readCalibration; upstream `camera_info_manager::CameraInfoManager` (`:86`, `loadCameraInfo` `:545`, `set_camera_info`)
ROS 1 use:   a camera info file at `camera_info_url` (`file://`, `package://`), a service that writes a new one
hypha today: nothing; the library needs roscpp and resource_retriever.
Impact:      The port reads a `[calibration]` table with the fields of the camera info YAML (matrices with rows, cols, data), checks their sizes, and drops `set_camera_info` and the URL forms. A calibration tool that wrote the YAML through the node cannot.
Evidence:    `test_parameters.cpp` `Calibration.*` (4 cases), `NodeTest.TheCalibrationIsTheCameraInfo`, `startup_badcalibration` (a camera matrix of 8 numbers: exit 78, "expected 9 elements, found 8").
Proposal:    A calibration reader for the ROS camera info YAML (or a documented TOML form) beside the standard messages.

[hypha DOCS] cpp-api.md section 9 describes a dotted name only for a list entry; `config("calibration.camera_matrix")` works for a nested table, and is not documented
Node:        src/camera_info.cpp:readMatrix
ROS 1 use:   a nested parameter group `camera_matrix/rows`
hypha today: section 9: "`config("controller")` scopes reads", "a nested table by a dotted name (`limits.max`)" in the paragraph on lists; the views of a nested table are not mentioned.
Impact:      Found by trying: `hypha::config("calibration.camera_matrix").requiredArray<double, 9>("data")` reads `[calibration.camera_matrix] data = [...]`, and the keys count as read (no unread-key refusal).
Evidence:    `test_parameters.cpp`: `Calibration.TheTableIsTheCameraInfoFileOfRos` passes; `startup_badcalibration`.
Proposal:    One sentence in section 9.

[hypha DOCS] Section 10.10 has no pattern for a test that drives an ApplicationNode in the process of the test against a fake device
Node:        test/test_node.cpp
ROS 1 use:   rostest with a node and a fake driver
hypha today: guide section 10.10: logic in classes without a `Node`, start-up as a process, the bus with `replay_check.sh`. cpp-api.md section 2 says a process reads one parameter file; nothing says that an `ApplicationNode` can be given a `hypha::Node` of the test and driven by hand.
Impact:      It works, and it is what makes a fake camera controllable from the test: `hypha::Node bus(name, file); ArenaCameraNode app; app.setup(bus); app.started(bus); bus.runFor(...)`, with a subscriber of the test on the same node. Because a process reads one file, a case with another configuration is another process: nine ctest entries of one executable (`--gtest_filter`).
Evidence:    `arena_camera_node_test_*` (9 entries, 11 s together).
Proposal:    Document the pattern in section 10.10 as a fourth level, with the one-file-per-process consequence.
```

## What is not finished, and what remains when the real SDK arrives

Not done here: everything against a real SDK and camera; the comparison with the ROS 1 node (no ROS, no SDK, no camera); `hypha launch` of the
unit; `hypha top`; the services, actions and rectification (above).

The steps, in order:

1. **Install the Arena SDK** (account, licence, the archive for the architecture of the build host; Linux, since the SDK has no
   macOS) and build with `-DARENA_SDK_ROOT=<root>`. Nothing of `cmake/ArenaSdk.cmake` has run: the layouts and library names are
   upstream's `Findarena_sdk.cmake`, copied by reading. The tests are built only against the double: with a real root they
   are not built, so a hardware smoke script has to be written for the camera (open, start, 100 frames, stop).
2. **Compile.** First compile errors are expected in the places where the double's headers are narrower than the SDK's:
   `GenICam::gcstring` to `std::string` conversions (`currentROSEncoding` copies `std::string(gcstring)`, as upstream), the
   `CPointer` conversions of `GetNode`, `IsReadable`/`IsWritable` overloads, `RequeueBuffer(IBuffer*)` with an `IImage*`,
   `GetImage(uint64_t)`, and the GenICam headers under C++23 (upstream compiled at `-std=gnu++11`). If they do not compile as C++23, compile `arena_device.cpp` alone as C++17: it includes the SDK and nothing of Hypha's message types except `sensor_msgs::Image`.
3. **Runtime library path**: the node needs `libarena.so`, `libgentl.so`, `libsave.so` and the GenICam libraries at run time (upstream
   relied on `/etc/ld.so.conf.d/Arena_SDK.conf`); set the install RPATH or the unit's `LD_LIBRARY_PATH`.
4. **Check the eight assumptions of the double** (above) on a camera, in this order: `CStringPtr pTriggerMode` of the enumeration
   is not null and `TriggerMode` is writable after `StartStream` (`startGrabbing` writes `TriggerMode=On`; if the log says no
   trigger is set, the camera free-runs); `GetImage(100)` throws `TimeoutException` and the stream continues; a pulled
   cable: what `IsConnected`, `GetImage`, `DestroyDevice` and `CloseSystem` do, and how long the camera takes to be found again (the 2 s retry
   and the 0.5 s wait are upstream's); `StartStream()`'s buffers at 5 MP; whether `GenericException` is a `std::exception` (otherwise
   `ArenaCameraNode::run` needs a second `catch`).
5. **GigE**: the two stream settings of master (packet size negotiation, resend) and the MTU, with the real link; jumbo frames.
6. **Re-measure** with a real frame source and link: the rate at 5 MP, the CPU of the node, the memory (the double's ten buffers go;
   the SDK's come), and the loss at the subscriber; `image_max_bytes` and the policy for the real format.
7. A real `[calibration]`: convert the camera's YAML, and see the CameraInfo downstream.

What could turn out different with a real camera, beyond the list above: the order and the number of node writes that the camera
accepts (features that are read-only in a state the double calls writable), the range of `AcquisitionFrameRate` before the enable
is set (the node reads `GetMax()` first, as upstream), the unit of `Gain` (dB in the double, as the setter's comment says
"percent" and upstream's clamp already confuses the two), the exposure range (the double: 28 µs to 1 s), a pixel format that
`genAPI2Ros` does not know (the node stops the run), an incomplete image from a lossy GigE link, and the time `StartStream`
takes at 5 MP.
