// Copyright 2020 Tier IV, Inc.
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

#ifndef AUTOWARE__IMAGE_TRANSPORT_DECOMPRESSOR__IMAGE_TRANSPORT_DECOMPRESSOR_HPP_
#define AUTOWARE__IMAGE_TRANSPORT_DECOMPRESSOR__IMAGE_TRANSPORT_DECOMPRESSOR_HPP_

// hypha port: the decoded image of edit 2 is a cv_bridge::CvImage, the stand-in of inc/cv_bridge.
#include <cv_bridge/cv_bridge.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <cstdint>
#include <span>
#include <string>

namespace autoware::image_preprocessor::image_transport_decompressor
{

/// hypha port: the decoding of decompress(), before its image is made into a message: the image of OpenCV, its
/// encoding and the header of the input.
cv_bridge::CvImage decode(
  const std_msgs::Header & header, const std::string & format, std::span<const uint8_t> data,
  const std::string & requested_encoding);

/// @brief Decompress @p compressed_image, copying its header into the returned image. "rgb8" and
/// "bgr8" force that encoding, any other requested one keeps the encoding the format field names.
/// @throws std::runtime_error when the payload cannot be decoded. A sensor sits at the far end of a
/// physical link, so that is an expected event rather than a defect of this function, and the
/// caller owns the policy for it.
sensor_msgs::msg::Image decompress(
  const sensor_msgs::msg::CompressedImage & compressed_image,
  const std::string & requested_encoding);

}  // namespace autoware::image_preprocessor::image_transport_decompressor

#endif  // AUTOWARE__IMAGE_TRANSPORT_DECOMPRESSOR__IMAGE_TRANSPORT_DECOMPRESSOR_HPP_
