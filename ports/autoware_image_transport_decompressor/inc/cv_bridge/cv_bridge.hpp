#pragma once

/// @file
/// Stand-in for the one part of ROS's cv_bridge that the decompressor reads: a CvImage (the header,
/// the encoding and the image of OpenCV) that makes a sensor_msgs/Image. cv_bridge's conversions
/// between encodings and its shared views are not here: the port's core and node need neither.

#include <opencv2/core.hpp>

#include <sensor_msgs/msg/image.hpp>

#include <cstring>
#include <stdexcept>
#include <string>

namespace cv_bridge
{

class CvImage
{
public:
  std_msgs::Header header;
  std::string encoding;
  cv::Mat image;

  /// The image as a message: the header and the encoding, the rows of the image in `data`.
  void toImageMsg(sensor_msgs::msg::Image & ros_image) const
  {
    ros_image.header = header;
    ros_image.height = static_cast<uint32_t>(image.rows);
    ros_image.width = static_cast<uint32_t>(image.cols);
    ros_image.encoding = encoding;
    ros_image.is_bigendian = false;
    ros_image.step = static_cast<uint32_t>(image.cols * image.elemSize());
    ros_image.data.resize(static_cast<size_t>(ros_image.step) * image.rows);
    copyRows(ros_image.data.data());
  }

  /// Writes the rows of the image, without padding, to @p destination (step * rows bytes).
  void copyRows(uint8_t * destination) const
  {
    const size_t row_bytes = static_cast<size_t>(image.cols) * image.elemSize();
    for (int row = 0; row < image.rows; ++row) {
      std::memcpy(destination + row * row_bytes, image.ptr(row), row_bytes);
    }
  }
};

}  // namespace cv_bridge
