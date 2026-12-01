# Upstream: autoware_tensorrt_yolox (on the CPU)

| | |
|---|---|
| URL | https://github.com/autowarefoundation/autoware_universe |
| Tag | `0.53.2` |
| Commit | `62a5739d4d5a34f27f6aa15702c8ff59fa4d862c` (62a5739) |
| Package | `perception/autoware_tensorrt_yolox` (version 0.53.0 in its `package.xml`) |
| Source | `.upstream/autoware_universe` (sparse), cloned from the URL by `scripts/fetch-vendor.sh` at the commit above |
| Weights | the official COCO `yolox_tiny.onnx` of the YOLOX repository (Megvii, Apache 2.0): `https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_tiny.onnx`, sha-256 `427cc366d34e27ff7a03e2899b5e3671425c262ea2291f88bb942bc1cc70b0f7`. Not committed: `scripts/fetch-vendor.sh` downloads it to `.upstream/autoware_yolox/` and checks the hash. The ONNX of the YOLOX repository is what upstream calls a "plain" model: the head outputs raw values, which the decoding of the port reads. |

The port is a deviation from the other Autoware ports in one thing: **upstream runs the network with TensorRT on a GPU, which no
developer machine of the playground has, and the port runs it with OpenCV's `dnn` module on the CPU** (no new dependency: OpenCV is
the image ports' own). The pre- and post-processing are upstream's. The port is named `autoware_yolox`, not `autoware_tensorrt_yolox`:
there is no TensorRT in it. About 50 ms for a 1280 x 827 frame on an Apple M-series core (YOLOX-tiny, 416 x 416).

## Licence (as fact)

- `LICENSE` of this directory is the `LICENSE` of `autoware_universe`: Apache License, Version 2.0.

## Files taken from upstream

Every edited line is preceded by a `// hypha port:` comment; the numbers are the changed lines of `diff` with the upstream file, comments included.

| File (upstream path in `perception/autoware_tensorrt_yolox/`) | Changed lines | SHA-256 of the upstream file | Edits |
|---|---|---|---|
| `src/label.cpp` | 8 | `c77d97cb` | 1 |
| `include/autoware/tensorrt_yolox/label.hpp` (`inc/`) | 0 | `9bf7b2c8` | |
| `test/test_label.cpp`, `test/test_image.jpg` | 0, 0 | `8f716d87`, `9c78df67` | |
| `src/tensorrt_yolox.cpp` (`f5080778`): `decodeOutputs`, `generateGridsAndStride`, `generateYoloxProposals`, `qsortDescentInplace`, `nmsSortedBboxes`, and `intersectionArea`, `Object` and `GridAndStride` of `include/.../tensorrt_yolox.hpp` (`fdb21637`) | | | 2, 3 |

The functions of the last row are in `src/yolox_decoder.cpp` and `inc/autoware/tensorrt_yolox/yolox_decoder.hpp`, as the class `YoloXDecoder`
(their bodies line for line).

Ported (the logic, in the order of the upstream code, without its TensorRT and ROS glue):

| Upstream | Port |
|---|---|
| `src/tensorrt_yolox_detector.cpp` (`6be01bc2`), `TrtYoloXDetector::detect`: the mapping of an object to the ROI and the classification of a `DetectedObjectWithFeature` (the class through the remap, an unmapped one dropped) | `src/yolox_node.cpp`: `YoloXNode::onImage` |
| `src/tensorrt_yolox.cpp`: `preprocessGpu` and `src/preprocess.cu`: the letterbox (bilinear resize to fit with the aspect ratio, 114 for the rest, 0 to 255, BGR) | `src/yolox_detector.cpp`: `Detector::detect`, with `cv::resize` |
| `src/tensorrt_yolox_node.cpp` (`b8e41067`): the parameters `model_path`, `score_threshold`, `nms_threshold`, `label_path`, `roi_remap_path` | the TOML of `config/` (`input_width`, `input_height`: what upstream reads from its engine) |

## Edits

1. **`label.cpp`**: `std::filesystem` for `std::experimental::filesystem` (libstdc++'s only), and `<sstream>` (which libstdc++ includes
   through `<fstream>`, libc++ does not).
2. **The decoding is a class of its own**: upstream's functions are private members of `TrtYoloX`, which owns the engine. `YoloXDecoder` has
   the five functions and what they read (the number of classes, the strides 8, 16 and 32, the thresholds, and the size of the input,
   which `decodeOutputs` asked the engine for).
3. **The two halves of the quicksort run one after the other**: upstream's `#pragma omp parallel sections` is not here (the sort is of the
   proposals above the threshold, a few dozen).
4. **The inference is OpenCV's `dnn`** (`cv::dnn::readNetFromONNX`, `blobFromImage`) instead of TensorRT with its CUDA kernels. The bilinear
   sampling of the kernel and OpenCV's `resize` differ in the rounding of a pixel: the boxes agree to a pixel or two.

## Not taken

- the multi-task head (the segmentation masks, the colour mask, the ROI overlap), `multiScalePreprocessGpu` and the multi-scale feedforward,
  the models with `EfficientNMS_TRT` inside, int8 calibration, DLA, `yolox_single_image_inference_node.cpp` and `build_only`;
- the annotated image of `~/out/image` (a debug picture drawn with `cv::rectangle`), the lazy subscription (`onConnect`), the debug
  publisher of the timings;
- `config/yolox_s_plus_opt.param.yaml`, the traffic-light parameters and their label files: the port runs the COCO tiny model.
  `config/coco_label.txt` and `config/roi_label_remap.csv` are the port's own: upstream's `label.txt` is "incompatible with models that output
  labels for the COCO dataset" (its README), so the 80 classes of COCO are named by the class of Autoware they are sent as (`PEDESTRIAN`,
  `BICYCLE`, `CAR`, `MOTORBIKE`, `BUS`, `TRUCK`, `ANIMAL`; `OTHER` for the rest, which the remap drops).

## New, with no upstream counterpart

`inc/autoware_yolox/*.h`, `src/yolox_detector.cpp`, `src/yolox_node.cpp`, `src/autoware_yolox.cpp`, `config/`, `CMakeLists.txt`, and `test/` but the two
upstream files (`test_yolox_decoder.cpp`: the decoder on a raw output made by hand; `test_yolox_detector.cpp` and `test_yolox_node.cpp`: the
real weights on the test image of upstream). Upstream's `test_tensorrt_yolox_detector.cpp` and `test_tensorrt_yolox_node.cpp` need a GPU.
