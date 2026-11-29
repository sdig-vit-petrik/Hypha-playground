// Copyright 2023 TIER IV, Inc.
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef AUTOWARE__TENSORRT_YOLOX__YOLOX_DECODER_HPP_
#define AUTOWARE__TENSORRT_YOLOX__YOLOX_DECODER_HPP_

// hypha port: the post-processing of upstream's TrtYoloX (tensorrt_yolox.hpp: Object, GridAndStride and the private functions of the
// decoding) as a class of its own, without the TensorRT engine: UPSTREAM.md, edit 2.

#include <opencv2/core.hpp>

#include <cstdint>
#include <vector>

namespace autoware::tensorrt_yolox
{
struct Object
{
  int32_t x_offset;
  int32_t y_offset;
  int32_t height;
  int32_t width;
  float score;
  int32_t type;
};

using ObjectArray = std::vector<Object>;

struct GridAndStride
{
  int grid0;
  int grid1;
  int stride;
};

class YoloXDecoder
{
public:
  /// @param num_class classes of the network, @param input_width, @param input_height the size of its input
  YoloXDecoder(
    int num_class, int input_width, int input_height, float score_threshold, float nms_threshold)
  : num_class_(num_class),
    input_width_(input_width),
    input_height_(input_height),
    score_threshold_(score_threshold),
    nms_threshold_(nms_threshold),
    output_strides_{8, 16, 32}
  {
  }

  /// The objects of the raw output of the network (anchors x (5 + classes) values): above the score threshold, after the suppression, in
  /// the pixels of the image of @p img_size that the letterbox @p scale made the input of (-1: the two scales of the sides).
  void decodeOutputs(float * prob, ObjectArray & objects, float scale, cv::Size & img_size) const;

private:
  void generateGridsAndStride(
    const int target_w, const int target_h, const std::vector<int> & strides,
    std::vector<GridAndStride> & grid_strides) const;
  void generateYoloxProposals(
    std::vector<GridAndStride> grid_strides, float * feat_blob, float prob_threshold,
    ObjectArray & objects) const;
  void qsortDescentInplace(ObjectArray & face_objects, int left, int right) const;
  inline void qsortDescentInplace(ObjectArray & objects) const
  {
    if (objects.empty()) {
      return;
    }
    qsortDescentInplace(objects, 0, objects.size() - 1);
  }

  inline float intersectionArea(const Object & a, const Object & b) const
  {
    cv::Rect a_rect(a.x_offset, a.y_offset, a.width, a.height);
    cv::Rect b_rect(b.x_offset, b.y_offset, b.width, b.height);
    cv::Rect_<float> inter = a_rect & b_rect;
    return inter.area();
  }

  // cspell: ignore Bboxes
  void nmsSortedBboxes(
    const ObjectArray & face_objects, std::vector<int> & picked, float nms_threshold) const;

  int num_class_;
  int input_width_;
  int input_height_;
  float score_threshold_;
  float nms_threshold_;
  std::vector<int> output_strides_;
};

}  // namespace autoware::tensorrt_yolox

#endif  // AUTOWARE__TENSORRT_YOLOX__YOLOX_DECODER_HPP_
