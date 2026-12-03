# Upstream: autoware_image_transport_decompressor

| | |
|---|---|
| URL | https://github.com/autowarefoundation/autoware_universe |
| Tag | `0.53.2` |
| Commit | `62a5739d4d5a34f27f6aa15702c8ff59fa4d862c` (62a5739) |
| Package | `sensing/autoware_image_transport_decompressor` (version 0.53.0 in its `package.xml`) |
| Source | `.upstream/autoware_universe` (sparse), cloned from the URL by `scripts/fetch-vendor.sh` at the commit above |

## Licence (as fact)

- `LICENSE` of this directory is the `LICENSE` of `autoware_universe`: Apache License, Version 2.0. `image_transport_decompressor.cpp`
  also carries the Willow Garage BSD notice that upstream keeps in the file (from `compressed_image_transport`); both stay as they are.

## Files taken from upstream

Every edited line is preceded by a `// hypha port:` comment; the numbers are the changed lines of `diff` with the upstream file, comments included.

| File (upstream path in `sensing/autoware_image_transport_decompressor/`) | Changed lines | SHA-256 of the upstream file | Edits |
|---|---|---|---|
| `src/image_transport_decompressor.cpp` | 35 | `d94caa15` | 1, 2, 3, 4 |
| `include/autoware/image_transport_decompressor/image_transport_decompressor.hpp` (`inc/`) | 10 | `cab4caa3` | 1, 2, 3 |
| `test/test_image_transport_decompressor.cpp` | 56 | `0c804009` | 5 |

## Edits

1. **`cv_bridge` is a stand-in** (`inc/cv_bridge/cv_bridge.hpp`): the `CvImage` (header, encoding, image) and its `toImageMsg(Image &)`,
   with the SDK's `sensor_msgs::Image` as the message. No conversions between encodings, no shared views of a message.
2. **`decode()`**: upstream's `decompress()` up to its `toImageMsg` is a function of its own, and `decompress()` is made of it with the
   unchanged signature. The node calls `decode()` and writes the rows of the decoded image into a loan of its output, so an image
   is copied once, from the decoder's image to the output's shared memory (upstream: the decoder's image, then `toImageMsg`'s copy
   into the message, then the middleware's copy at the publish). The decoder cannot write into the loan itself: the size of the
   image is only known after the decode.
3. **The bytes are a span**: a message the node reads in place (`hypha::View`) has its bytes as a `std::span`; `decode()` takes the
   header, the format and the span, and `cv::Mat` views them as they are (`decompress()` passes the vector's).
4. **The encoding names are `std::string`** in the `image_encodings.h` of `ports/hypha_companions` (`const char *` in ROS 2): the table of the colour
   conversions holds `std::string`.
5. **The upstream test**: the two tests that pass the malformed 16-bit and grayscale messages through `cv_bridge::toCvCopy` are not
   here (the stand-in has no conversions); what they pin (those messages are inconsistent) the table of cases pins with
   `is_consistent_with_encoding`. `test_image_transport_decompressor_node.cpp` (`3f331c60`) drives the ROS node over rclcpp: not taken,
   `test/test_decompressor_step.cpp` is its counterpart on the cycle.

## New, with no upstream counterpart

`src/image_transport_decompressor_node.cpp`, `inc/autoware_image_transport_decompressor/image_transport_decompressor_node.h` (the cycle),
`src/autoware_image_transport_decompressor.cpp` (the process), `config/autoware_image_transport_decompressor.toml` (the parameter
`encoding` of upstream's `image_transport_decompressor.param.yaml`, and two bounds the ROS node had none of: `max_queue_size` and
`image_max_bytes`), `CMakeLists.txt`, and `test/` but the upstream test.
