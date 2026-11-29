// The step without a bus: hypha::testing::StepHarness runs ImageTransportDecompressorNode::step() on the
// compressed images the test delivers. The parameter file is this test's (autoware_image_transport_decompressor_test.toml).

#include <hypha/hypha.h>
#include <hypha/testing.h>

#include "autoware/image_transport_decompressor/image_transport_decompressor.hpp"
#include "autoware_image_transport_decompressor/image_transport_decompressor_node.h"

#include <opencv2/imgcodecs.hpp>

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <vector>

namespace {

using autoware_image_transport_decompressor::ImageTransportDecompressorNode;
using CompressedImage = ImageTransportDecompressorNode::CompressedImage;
using Image = ImageTransportDecompressorNode::Image;
using hypha::Time;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 20'000 * kMilli;

hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

/// A JPEG of a gradient, as the camera link sends it ("bgr8; jpeg compressed bgr8").
CompressedImage makeJpeg(int width, int height, uint32_t seq)
{
    cv::Mat picture(height, width, CV_8UC3);
    for (int row = 0; row < height; ++row) {
        for (int column = 0; column < width; ++column) {
            picture.at<cv::Vec3b>(row, column) = cv::Vec3b(column * 3, row * 5, 200);
        }
    }
    CompressedImage message;
    message.header.stamp.secs = seq;
    message.header.frame_id = "camera_top/camera_link";
    message.format = "bgr8; jpeg compressed bgr8";
    cv::imencode(".jpg", picture, message.data, {cv::IMWRITE_JPEG_QUALITY, 90});
    return message;
}

class DecompressorStep : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        this->configuration = std::make_unique<hypha::ConfigContext>(DECOMPRESSOR_TEST_CONFIG);
        this->node = std::make_unique<ImageTransportDecompressorNode>();
        this->harness = std::make_unique<hypha::testing::StepHarness>(*this->node);
    }

    void TearDown() override
    {
        this->harness.reset();
        this->node.reset();
        this->configuration.reset();
    }

    std::vector<Image> stepOnce(const std::vector<CompressedImage>& images)
    {
        this->harness->deliver(this->node->input, images, Time::fromNanos(kStart));
        this->harness->step(*this->node, stepAt(kStart + 10 * kMilli));
        return this->harness->sent(this->node->output);
    }

    std::unique_ptr<hypha::ConfigContext>        configuration;
    std::unique_ptr<ImageTransportDecompressorNode> node;
    std::unique_ptr<hypha::testing::StepHarness> harness;
};

}  // namespace

TEST_F(DecompressorStep, AnImageIsSentAsTheCoreDecompressesIt)
{
    const CompressedImage compressed = makeJpeg(72, 46, 7);
    const std::vector<Image> sent = this->stepOnce({compressed});

    ASSERT_EQ(sent.size(), 1U);
    const Image expected = autoware::image_preprocessor::image_transport_decompressor::decompress(compressed, "default");
    EXPECT_EQ(sent.front().data, expected.data);
    EXPECT_EQ(sent.front().width, 72U);
    EXPECT_EQ(sent.front().height, 46U);
    EXPECT_EQ(sent.front().step, 72U * 3U);
    EXPECT_EQ(sent.front().encoding, "bgr8");
    // the header (the stamp, the frame) is the input's
    EXPECT_EQ(sent.front().header.frame_id, "camera_top/camera_link");
    EXPECT_EQ(sent.front().header.stamp.secs, 7U);
}

TEST_F(DecompressorStep, TheDecodedPixelsAreTheJpegsOwn)
{
    // lossy, but near: the gradient within the quantisation of quality 90
    const CompressedImage compressed = makeJpeg(72, 46, 1);
    const std::vector<Image> sent = this->stepOnce({compressed});
    ASSERT_EQ(sent.size(), 1U);
    const cv::Mat decoded(46, 72, CV_8UC3, const_cast<uint8_t*>(sent.front().data.data()));
    for (int row = 0; row < 46; row += 9) {
        for (int column = 0; column < 72; column += 9) {
            const cv::Vec3b pixel = decoded.at<cv::Vec3b>(row, column);
            EXPECT_NEAR(pixel[0], column * 3, 12) << row << "," << column;
            EXPECT_NEAR(pixel[1], row * 5, 12) << row << "," << column;
            EXPECT_NEAR(pixel[2], 200, 12) << row << "," << column;
        }
    }
}

TEST_F(DecompressorStep, EveryImageOfAStepComesOutInOrder)
{
    const std::vector<Image> sent = this->stepOnce({makeJpeg(40, 30, 1), makeJpeg(64, 48, 2)});
    ASSERT_EQ(sent.size(), 2U);
    EXPECT_EQ(sent[0].header.stamp.secs, 1U);
    EXPECT_EQ(sent[0].width, 40U);
    EXPECT_EQ(sent[1].header.stamp.secs, 2U);
    EXPECT_EQ(sent[1].width, 64U);
}

TEST_F(DecompressorStep, AnUndecodableImageSendsNothingAndTheNextOneIsDecoded)
{
    CompressedImage broken = makeJpeg(40, 30, 1);
    broken.data = {0x01, 0x02, 0x03, 0x04, 0x05};
    const std::vector<Image> sent = this->stepOnce({broken, makeJpeg(40, 30, 2)});
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(sent.front().header.stamp.secs, 2U);
}
