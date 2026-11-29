# Upstream: image_proc (rectify, resize) and image_geometry

| | image_proc | image_geometry |
|---|---|---|
| URL | https://github.com/ros-perception/image_pipeline | https://github.com/ros-perception/vision_opencv |
| Branch | `jazzy` | `jazzy` |
| Commit | `6c3df3099bc7b1ec92215719215c8eefd0d3aa69` (6c3df30) | `49ed4e5e5104f9d53cddec68c87e8f5c8983a361` (49ed4e5) |
| Package | `image_proc` 5.0.13: `src/rectify.cpp`, `src/resize.cpp` | `image_geometry` 4.1.0: `PinholeCameraModel` |
| Source | `.upstream/image_pipeline` (sparse), by `scripts/fetch-vendor.sh` | `.upstream/vision_opencv` (sparse), by `scripts/fetch-vendor.sh` |

The Autoware stack takes its rectification and resizing of the camera images from these two nodes (the pipeline of `autoware_universe` launches `image_proc`).

## Licence (as fact)

- `LICENSE` is the `LICENSE` of `image_pipeline` (BSD, with the notices of the files); `LICENSE-image_geometry-BSD` and
  `LICENSE-image_geometry-Apache` are the two of `vision_opencv` (the package.xml of `image_geometry` says both).

## Files taken from upstream

Every edited line is preceded by a `// hypha port:` comment; the numbers are the changed lines of `diff` with the upstream file, comments included.

| File | Changed lines | SHA-256 of the upstream file | Edits |
|---|---|---|---|
| `image_geometry/src/pinhole_camera_model.cpp` | 14 | `fc7fff51` | 1 |
| `image_geometry/include/image_geometry/pinhole_camera_model.hpp`, `visibility_control.hpp` (`inc/image_geometry/`) | 0, 0 | `e610d515`, `77923ba6` | |
| `image_geometry/test/utest.cpp` (`test/test_pinhole_camera_model.cpp`) | 24 | `e0bbec1d` | 1 |

`image_geometry`'s `stereo_camera_model` and its other two tests are not taken (nothing in the port uses them).

## Ported from `image_proc` (no file of upstream is copied: the bodies of the node callbacks)

| Upstream | Port |
|---|---|
| `src/rectify.cpp` (`f5d05194`), `RectifyNode::imageCb` from the check of the calibration (`k[0] == 0`), the pass-through of a camera without distortion, `model_.fromCameraInfo`, `model_.rectifyImage` | `src/rectify.cpp`: `Rectifier::rectify`, the same lines in the same order |
| `src/resize.cpp` (`0227135b`), `ResizeNode::imageCb` from the `cv::resize`, and the scaling of the camera info (`K`, `P`, `roi`) | `src/resize.cpp`: `resize`, the same lines; `resizedSize` is the size that `cv::resize` makes, for the loan |
| the two constructors: `declare_parameter` of `interpolation`, `use_scale`, `scale_height`, `scale_width`, `height`, `width`, `queue_size` | the TOML files of `config/` (`queue_size` is `max_queue_size`, 1 to 2, the depth of the images' service policy) |

## Edits

1. **The camera info has its ROS 1 field names** (`D`, `K`, `R`, `P`: the SDK's `sensor_msgs::CameraInfo`): `pinhole_camera_model.cpp`
   and the test read `d`, `k`, `r`, `p`; the same in the two ported bodies.
2. **The camera info is the newest one, not the one of the image's stamp**: the upstream nodes subscribe to the image and its info
   together (`image_transport::create_camera_subscription`, which pairs them by stamp); the node here takes the newest calibration
   of `camera_info` (`Latest`) with each image. A calibration does not change from frame to frame, and the cameras of the Isuzu bags
   send the same one with every image. An image before the first camera info is dropped (logged).
3. **Matrices over the bytes, no `cv_bridge`**: `inc/image_proc/image_mat.h` makes a `cv::Mat` over the bytes of a message (the
   bytes of a view, where they arrived: no copy) from its encoding, depth and channels, as `cv_bridge::toCvShare` does; there are no conversions
   between encodings. The result is written by OpenCV into a matrix over a loan of the output (a result of the size and type of
   the matrix is left where it is by `cv::remap` and `cv::resize`): rectify and resize copy no pixel. A camera without distortion
   is the one exception: upstream publishes the input message as it is, the node copies it into its loan.
4. **No lazy subscription, no tracing, no image_transport**: upstream subscribes only while somebody listens; the cycle runs on
   every image. `TRACEPOINT`s, `image_transport`'s transport hints and the QoS discovery of `getTopicQosProfile` are not here.
5. **Upstream's `use_scale = false` with the default `height = -1`** gives a negative scale of the camera info (`-1 / height`): kept,
   as the bodies are. The image is resized to the size of the input then (`height == -1` means the input's); only the info is wrong.

## New, with no upstream counterpart

`inc/image_proc_nodes/*.h`, `src/*_node.cpp` (the two cycles), `src/image_proc_*.cpp` (the processes), `inc/image_proc/image_mat.h`,
`inc/image_proc/{rectify,resize}.hpp`, `config/`, `CMakeLists.txt`, and `test/` but the upstream test.
Upstream's test of the rectify node (`test/test_rectify.cpp`, over rclcpp) is not taken: `test/test_image_proc_step.cpp` checks the same
node on the cycle, against OpenCV's own maps of the same calibration.
