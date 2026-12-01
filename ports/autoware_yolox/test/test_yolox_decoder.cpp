// The decoder on a raw output made by hand: 3 classes on an input of 64 x 64, so 64 + 16 + 4 anchors of 8 values (x, y, log w, log h,
// objectness, the three class scores) at the strides 8, 16 and 32.

#include "autoware/tensorrt_yolox/yolox_decoder.hpp"

#include <gtest/gtest.h>

#include <cmath>
#include <vector>

namespace {

using autoware::tensorrt_yolox::Object;
using autoware::tensorrt_yolox::ObjectArray;
using autoware::tensorrt_yolox::YoloXDecoder;

constexpr int kClasses = 3;
constexpr int kValues = kClasses + 5;
constexpr int kAnchors = 64 + 16 + 4;

/// A raw output with nothing in it; the anchor of the stride 8 grid (g0, g1) is at 8 * g1 + g0.
std::vector<float> emptyOutput()
{
    return std::vector<float>(static_cast<size_t>(kAnchors) * kValues, 0.0F);
}

/// An object of the class @p cls on the anchor @p anchor: a box of w x h (the network sends its logarithm) at (dx, dy) of the cell.
void put(std::vector<float>& out, int anchor, float dx, float dy, float w, float h, float objectness, int cls, float class_score)
{
    float* a = out.data() + static_cast<size_t>(anchor) * kValues;
    a[0] = dx;
    a[1] = dy;
    a[2] = std::log(w / 8.0F);
    a[3] = std::log(h / 8.0F);
    a[4] = objectness;
    a[5 + cls] = class_score;
}

ObjectArray decode(std::vector<float> out, float scale, cv::Size image, float score = 0.35F, float nms = 0.7F)
{
    const YoloXDecoder decoder(kClasses, 64, 64, score, nms);
    ObjectArray objects;
    decoder.decodeOutputs(out.data(), objects, scale, image);
    return objects;
}

}  // namespace

TEST(YoloXDecoder, AnAnchorBecomesABoxAtItsCellOfTheImage)
{
    std::vector<float> out = emptyOutput();
    put(out, 8 * 3 + 2, 0.5F, 0.5F, 16.0F, 24.0F, 0.9F, 1, 0.95F);  // the cell (2, 3) of stride 8: its centre is (20, 28)
    const ObjectArray objects = decode(out, 1.0F, cv::Size(64, 64));
    ASSERT_EQ(objects.size(), 1U);
    EXPECT_EQ(objects[0].type, 1);
    EXPECT_NEAR(objects[0].score, 0.9F * 0.95F, 1e-6);
    EXPECT_EQ(objects[0].x_offset, 12);  // 20 - 16 / 2
    EXPECT_EQ(objects[0].y_offset, 16);  // 28 - 24 / 2
    EXPECT_EQ(objects[0].width, 16);
    EXPECT_EQ(objects[0].height, 24);
}

TEST(YoloXDecoder, TheBoxIsInThePixelsOfTheImageThatTheLetterboxScaled)
{
    std::vector<float> out = emptyOutput();
    put(out, 8 * 3 + 2, 0.5F, 0.5F, 16.0F, 24.0F, 0.9F, 1, 0.95F);
    // the image was twice as large as the input: scale 0.5, the box twice as large
    const ObjectArray objects = decode(out, 0.5F, cv::Size(128, 128));
    ASSERT_EQ(objects.size(), 1U);
    EXPECT_EQ(objects[0].x_offset, 24);
    EXPECT_EQ(objects[0].y_offset, 32);
    EXPECT_EQ(objects[0].width, 32);
    EXPECT_EQ(objects[0].height, 48);
}

TEST(YoloXDecoder, ABoxOutsideTheImageIsClippedToIt)
{
    std::vector<float> out = emptyOutput();
    put(out, 0, 0.0F, 0.0F, 24.0F, 24.0F, 0.9F, 0, 0.9F);  // the cell (0, 0): its box starts at (-12, -12)
    const ObjectArray objects = decode(out, 1.0F, cv::Size(64, 64));
    ASSERT_EQ(objects.size(), 1U);
    EXPECT_EQ(objects[0].x_offset, 0);
    EXPECT_EQ(objects[0].y_offset, 0);
    EXPECT_EQ(objects[0].width, 12);
    EXPECT_EQ(objects[0].height, 12);
}

TEST(YoloXDecoder, AScoreBelowTheThresholdIsDropped)
{
    std::vector<float> out = emptyOutput();
    put(out, 20, 0.5F, 0.5F, 16.0F, 16.0F, 0.5F, 2, 0.6F);  // 0.3 < 0.35
    EXPECT_TRUE(decode(out, 1.0F, cv::Size(64, 64)).empty());
    EXPECT_EQ(decode(out, 1.0F, cv::Size(64, 64), 0.25F).size(), 1U);
}

TEST(YoloXDecoder, ANearbyBoxOfALowerScoreIsSuppressedAndADistantOneIsNot)
{
    std::vector<float> out = emptyOutput();
    put(out, 8 * 3 + 2, 0.5F, 0.5F, 16.0F, 16.0F, 0.9F, 1, 0.95F);  // the strongest
    put(out, 8 * 3 + 3, 0.5F, 0.5F, 16.0F, 16.0F, 0.8F, 1, 0.9F);   // the next cell: 8 pixels on, the IoU of the boxes is 1/3
    put(out, 8 * 3 + 3, 0.0F, 0.5F, 16.0F, 16.0F, 0.8F, 1, 0.9F);   // (the same anchor, written again) 4 pixels from the first: IoU 0.6
    put(out, 8 * 6 + 6, 0.5F, 0.5F, 12.0F, 12.0F, 0.9F, 0, 0.9F);   // distant
    // both are below 0.7 with the first: kept; with a threshold of 0.5 the nearer is suppressed
    const ObjectArray kept = decode(out, 1.0F, cv::Size(64, 64), 0.35F, 0.7F);
    ASSERT_EQ(kept.size(), 3U);
    EXPECT_GE(kept[0].score, kept[1].score);  // strongest first
    EXPECT_GE(kept[1].score, kept[2].score);
    const ObjectArray fewer = decode(out, 1.0F, cv::Size(64, 64), 0.35F, 0.5F);
    ASSERT_EQ(fewer.size(), 2U);
    EXPECT_NEAR(fewer[0].score, 0.9F * 0.95F, 1e-6);
    EXPECT_EQ(fewer[1].type, 0);  // the distant one
}

TEST(YoloXDecoder, TheSameBoxOfTwoAnchorsOfTheNetworkIsOneObject)
{
    std::vector<float> out = emptyOutput();
    // the cell (2, 2) of stride 8 and the cell (1, 1) of stride 16 hold the same box (centre (20, 20), 16 x 16)
    put(out, 8 * 2 + 2, 0.5F, 0.5F, 16.0F, 16.0F, 0.9F, 1, 0.95F);
    float* a = out.data() + static_cast<size_t>(64 + 4 * 1 + 1) * kValues;
    a[0] = 0.25F;
    a[1] = 0.25F;
    a[2] = std::log(16.0F / 16.0F);
    a[3] = std::log(16.0F / 16.0F);
    a[4] = 0.8F;
    a[5 + 1] = 0.9F;
    const ObjectArray objects = decode(out, 1.0F, cv::Size(64, 64));
    ASSERT_EQ(objects.size(), 1U);
    EXPECT_NEAR(objects[0].score, 0.9F * 0.95F, 1e-6);
}
