#pragma once

/// @file
/// An image message as an OpenCV matrix, over the bytes it holds: the part of cv_bridge that
/// image_proc's rectify and resize need (cv_bridge::toCvShare, and the CvImage that writes a
/// message), without a copy. No conversion between encodings: an encoding is a depth and a count
/// of channels, as `sensor_msgs::image_encodings` tells, and a message of another kind (YUV, Bayer
/// packed) is refused, as cv_bridge refuses one it cannot name a type of.

#include <opencv2/core.hpp>

#include <sensor_msgs/image_encodings.h>

#include <cstdint>
#include <span>
#include <stdexcept>
#include <string>

namespace image_proc {

/// The OpenCV type of the pixels of @p encoding. @throws std::invalid_argument for an encoding without a depth and a count of channels.
inline int cvType(const std::string& encoding)
{
    namespace enc = sensor_msgs::image_encodings;
    const int depth = enc::bitDepth(encoding);
    const int channels = enc::numChannels(encoding);
    if (!(depth == 8 || depth == 16 || depth == 32) || channels < 1 || channels > 4) {
        throw std::invalid_argument("the encoding '" + encoding + "' has no OpenCV type");
    }
    const bool floating = encoding.starts_with("32F") || encoding.starts_with("64F");
    const int cvDepth = depth == 8 ? CV_8U : depth == 16 ? CV_16U : (floating ? CV_32F : CV_32S);
    return CV_MAKETYPE(cvDepth, channels);
}

/// The pixels of a message (an Image, or a View of one) as a matrix over its bytes.
/// @throws std::invalid_argument for an encoding without a type, or a step or a size of data that do not fit the rows.
template <typename ImageLike>
cv::Mat matOf(const ImageLike& image)
{
    const int type = cvType(image.encoding);
    const std::span<const uint8_t> bytes(image.data.data(), image.data.size());
    if (image.step < image.width * CV_ELEM_SIZE(type) || bytes.size() < static_cast<size_t>(image.step) * image.height) {
        throw std::invalid_argument("the image of " + std::to_string(image.width) + " x " + std::to_string(image.height)
                                    + " in '" + image.encoding + "' does not fit its step or its data");
    }
    return cv::Mat(
        static_cast<int>(image.height), static_cast<int>(image.width), type, const_cast<uint8_t*>(bytes.data()), image.step);
}

}  // namespace image_proc
