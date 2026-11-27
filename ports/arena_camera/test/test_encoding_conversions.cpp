// The encoding conversions of upstream (encoding_conversions.cpp), which has no tests of its own.

#include <gtest/gtest.h>

#include <sensor_msgs/image_encodings.h>

#include "arena_camera/encoding_conversions.h"

namespace {

using arena_camera::encoding_conversions::genAPI2Ros;
using arena_camera::encoding_conversions::ros2GenAPI;
namespace encodings = sensor_msgs::image_encodings;

struct Pair
{
    std::string ros;
    std::string gen_api;
};

// The ROS encodings that have a GenICam pixel format, and the format.
const std::vector<Pair>& supported()
{
    static const std::vector<Pair> pairs = {
        {encodings::MONO8, "Mono8"},
        {encodings::MONO16, "Mono16"},
        {encodings::CONFIDENCE16, "Confidence16"},
        {encodings::COORD3D_ABC16, "Coord3D_ABC16"},
        {encodings::COORD3D_ABCY16, "Coord3D_ABCY16"},
        {encodings::BGR8, "BGR8"},
        {encodings::RGB8, "RGB8"},
        {encodings::BAYER_BGGR8, "BayerBG8"},
        {encodings::BAYER_GBRG8, "BayerGB8"},
        {encodings::BAYER_RGGB8, "BayerRG8"},
        {encodings::BAYER_RGGB16, "BayerRG16"},
    };
    return pairs;
}

}  // namespace

TEST(EncodingConversions, EveryRosEncodingOfTheListHasItsPixelFormat)
{
    for (const Pair& pair : supported()) {
        std::string gen_api;
        EXPECT_TRUE(ros2GenAPI(pair.ros, gen_api)) << pair.ros;
        EXPECT_EQ(gen_api, pair.gen_api) << pair.ros;
    }
}

TEST(EncodingConversions, ThePixelFormatsComeBackAsTheEncodingsOfTheCameraDelivers)
{
    // Mono16 and Confidence16 are both 16UC1, and the 3D formats are the OpenCV types 16UC3 and 16UC4.
    const std::vector<Pair> expected = {
        {encodings::MONO8, "Mono8"},         {encodings::TYPE_16UC1, "Mono16"},
        {encodings::TYPE_16UC1, "Confidence16"}, {encodings::TYPE_16UC3, "Coord3D_ABC16"},
        {encodings::TYPE_16UC4, "Coord3D_ABCY16"}, {encodings::BGR8, "BGR8"},
        {encodings::RGB8, "RGB8"},           {encodings::BAYER_BGGR8, "BayerBG8"},
        {encodings::BAYER_GBRG8, "BayerGB8"}, {encodings::BAYER_RGGB8, "BayerRG8"},
        {encodings::BAYER_RGGB16, "BayerRG16"},
    };
    for (const Pair& pair : expected) {
        std::string ros;
        EXPECT_TRUE(genAPI2Ros(pair.gen_api, ros)) << pair.gen_api;
        EXPECT_EQ(ros, pair.ros) << pair.gen_api;
    }
}

TEST(EncodingConversions, AnEncodingWithNoPixelFormatIsRefused)
{
    for (const std::string& ros : {encodings::RGBA8, encodings::BGRA8, encodings::RGB16, encodings::BAYER_GRBG8,
                                   encodings::BAYER_BGGR16, encodings::YUV422, std::string("nonsense"), std::string()}) {
        std::string gen_api = "untouched";
        EXPECT_FALSE(ros2GenAPI(ros, gen_api)) << ros;
        EXPECT_EQ(gen_api, "untouched");
    }
}

TEST(EncodingConversions, APixelFormatWithNoRosEncodingIsRefused)
{
    for (const std::string& gen_api : {"Mono10", "Mono12", "BayerRG12p", "YCbCr422_8", "mono8", ""}) {
        std::string ros = "untouched";
        EXPECT_FALSE(genAPI2Ros(gen_api, ros)) << gen_api;
        EXPECT_EQ(ros, "untouched");
    }
}
