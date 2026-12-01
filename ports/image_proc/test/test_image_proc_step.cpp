// The steps without a bus: hypha::testing::StepHarness runs RectifyNode::step() and ResizeNode::step() on the
// images and camera infos the test delivers. The parameter files are this test's (image_proc_*_test.toml).

#include <hypha/hypha.h>
#include <hypha/testing.h>

#include "image_proc/image_mat.h"
#include "image_proc_nodes/rectify_node.h"
#include "image_proc_nodes/resize_node.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include <sensor_msgs/distortion_models.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <cstring>
#include <memory>
#include <vector>

namespace {

using hypha::Time;
using sensor_msgs::CameraInfo;
using sensor_msgs::Image;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 20'000 * kMilli;

hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

// The calibration of the upstream test of the rectification (vision_opencv's image_geometry test).
constexpr double kD[5] = {-0.363528858080088, 0.16117037733986861, -8.1109585007538829e-05, -0.00044776712298447841, 0.0};
constexpr double kK[9] = {430.15433020105519, 0.0, 311.71339830549732, 0.0, 430.60920415473657, 221.06824942698509, 0.0, 0.0, 1.0};
constexpr double kR[9] = {0.99806560714807102, 0.0068562422224214027, 0.061790256276695904, -0.0067522959054715113,
                          0.99997541519165112, -0.0018909025066874664, -0.061801701660692349, 0.0014700186639396652,
                          0.99808736527268516};
constexpr double kP[12] = {295.53402059708782, 0.0, 285.55760765075684, 0.0, 0.0, 295.53402059708782, 223.29617881774902, 0.0,
                           0.0, 0.0, 1.0, 0.0};

CameraInfo makeInfo(bool distorted = true)
{
    CameraInfo info;
    info.header.frame_id = "camera";
    info.height = 480;
    info.width = 640;
    info.distortion_model = sensor_msgs::distortion_models::PLUMB_BOB;
    if (distorted) {
        info.D.assign(kD, kD + 5);
    } else {
        info.D.assign(5, 0.0);
    }
    std::copy(kK, kK + 9, info.K.begin());
    std::copy(kR, kR + 9, info.R.begin());
    std::copy(kP, kP + 12, info.P.begin());
    return info;
}

/// A grid and a gradient, as a bgr8 image of the size of the calibration, stamped @p seq seconds.
Image makeImage(int seq)
{
    cv::Mat picture(480, 640, CV_8UC3);
    for (int row = 0; row < 480; ++row) {
        for (int column = 0; column < 640; ++column) {
            const bool line = row % 48 < 5 || column % 64 < 5;
            picture.at<cv::Vec3b>(row, column) = line ? cv::Vec3b(255, 255, 255) : cv::Vec3b(column / 3, row / 3, 90);
        }
    }
    Image image;
    image.header.frame_id = "camera";
    image.header.stamp.secs = seq;
    image.height = 480;
    image.width = 640;
    image.encoding = "bgr8";
    image.step = 640 * 3;
    image.data.assign(picture.data, picture.data + picture.total() * picture.elemSize());
    return image;
}

template <typename Node>
class Rig
{
  public:
    explicit Rig(const char* config)
    {
        this->configuration = std::make_unique<hypha::ConfigContext>(config);
        this->node = std::make_unique<Node>();
        this->harness = std::make_unique<hypha::testing::StepHarness>(*this->node);
    }

    ~Rig()
    {
        this->harness.reset();
        this->node.reset();
        this->configuration.reset();
    }

    std::unique_ptr<hypha::ConfigContext> configuration;
    std::unique_ptr<Node> node;
    std::unique_ptr<hypha::testing::StepHarness> harness;
};

}  // namespace

TEST(RectifyStep, AnImageIsRectifiedAsOpenCvDoes)
{
    Rig<image_proc_nodes::RectifyNode> rig(RECTIFY_TEST_CONFIG);
    const CameraInfo info = makeInfo();
    const Image image = makeImage(3);
    rig.harness->deliver(rig.node->camera_info, info, Time::fromNanos(kStart));
    rig.harness->deliver(rig.node->image, std::vector<Image>{image}, Time::fromNanos(kStart));
    rig.harness->step(*rig.node, stepAt(kStart + 10 * kMilli));
    const std::vector<Image> sent = rig.harness->sent(rig.node->image_rect);

    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(sent.front().header.stamp.secs, 3);
    EXPECT_EQ(sent.front().header.frame_id, "camera");
    EXPECT_EQ(sent.front().encoding, "bgr8");
    EXPECT_EQ(sent.front().width, 640U);
    EXPECT_EQ(sent.front().height, 480U);
    EXPECT_EQ(sent.front().step, 640U * 3U);

    // The reference: OpenCV's own maps of the calibration, and its remap
    const cv::Mat camera(3, 3, CV_64F, const_cast<double*>(kK));
    const cv::Mat distortion(1, 5, CV_64F, const_cast<double*>(kD));
    const cv::Mat rotation(3, 3, CV_64F, const_cast<double*>(kR));
    const cv::Mat projection(3, 4, CV_64F, const_cast<double*>(kP));
    cv::Mat mapx, mapy, expected;
    cv::initUndistortRectifyMap(camera, distortion, rotation, projection.colRange(0, 3), cv::Size(640, 480), CV_16SC2, mapx, mapy);  // the fixed-point maps of image_geometry
    cv::remap(image_proc::matOf(image), expected, mapx, mapy, cv::INTER_LINEAR);
    const cv::Mat got = image_proc::matOf(sent.front());
    EXPECT_EQ(cv::norm(got, expected, cv::NORM_INF), 0.0);
    // and it is not the input: the lens distortion is gone
    EXPECT_GT(cv::norm(got, image_proc::matOf(image), cv::NORM_INF), 50.0);
}

TEST(RectifyStep, ACameraWithoutDistortionIsSentAsItIs)
{
    Rig<image_proc_nodes::RectifyNode> rig(RECTIFY_TEST_CONFIG);
    const Image image = makeImage(4);
    rig.harness->deliver(rig.node->camera_info, makeInfo(false), Time::fromNanos(kStart));
    rig.harness->deliver(rig.node->image, std::vector<Image>{image}, Time::fromNanos(kStart));
    rig.harness->step(*rig.node, stepAt(kStart + 10 * kMilli));
    const std::vector<Image> sent = rig.harness->sent(rig.node->image_rect);
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(sent.front().data, image.data);
}

TEST(RectifyStep, AnUncalibratedCameraSendsNothing)
{
    Rig<image_proc_nodes::RectifyNode> rig(RECTIFY_TEST_CONFIG);
    CameraInfo info = makeInfo();
    info.K[0] = 0.0;
    rig.harness->deliver(rig.node->camera_info, info, Time::fromNanos(kStart));
    rig.harness->deliver(rig.node->image, std::vector<Image>{makeImage(1)}, Time::fromNanos(kStart));
    rig.harness->step(*rig.node, stepAt(kStart + 10 * kMilli));
    EXPECT_TRUE(rig.harness->sent(rig.node->image_rect).empty());
}

TEST(RectifyStep, AnImageBeforeTheFirstCameraInfoIsDroppedAndTheNextOneIsNot)
{
    Rig<image_proc_nodes::RectifyNode> rig(RECTIFY_TEST_CONFIG);
    rig.harness->deliver(rig.node->image, std::vector<Image>{makeImage(1)}, Time::fromNanos(kStart));
    rig.harness->step(*rig.node, stepAt(kStart + 10 * kMilli));
    EXPECT_TRUE(rig.harness->sent(rig.node->image_rect).empty());

    rig.harness->deliver(rig.node->camera_info, makeInfo(), Time::fromNanos(kStart + 50 * kMilli));
    rig.harness->deliver(rig.node->image, std::vector<Image>{makeImage(2)}, Time::fromNanos(kStart + 50 * kMilli));
    rig.harness->step(*rig.node, stepAt(kStart + 60 * kMilli));
    EXPECT_EQ(rig.harness->sent(rig.node->image_rect).size(), 1U);
}

TEST(ResizeStep, AnImageIsResizedAsOpenCvDoesAndItsInfoScalesWithIt)
{
    Rig<image_proc_nodes::ResizeNode> rig(RESIZE_TEST_CONFIG);
    const CameraInfo info = makeInfo();
    const Image image = makeImage(5);
    rig.harness->deliver(rig.node->camera_info, info, Time::fromNanos(kStart));
    rig.harness->deliver(rig.node->image, std::vector<Image>{image}, Time::fromNanos(kStart));
    rig.harness->step(*rig.node, stepAt(kStart + 10 * kMilli));
    const std::vector<Image> sent = rig.harness->sent(rig.node->image_out);
    const std::vector<CameraInfo> sent_info = rig.harness->sent(rig.node->camera_info_out);

    ASSERT_EQ(sent.size(), 1U);
    EXPECT_EQ(sent.front().width, 320U);
    EXPECT_EQ(sent.front().height, 240U);
    EXPECT_EQ(sent.front().step, 320U * 3U);
    EXPECT_EQ(sent.front().encoding, "bgr8");
    EXPECT_EQ(sent.front().header.stamp.secs, 5);
    cv::Mat expected;
    cv::resize(image_proc::matOf(image), expected, cv::Size(0, 0), 0.5, 0.5, cv::INTER_LINEAR);
    EXPECT_EQ(cv::norm(image_proc::matOf(sent.front()), expected, cv::NORM_INF), 0.0);

    ASSERT_EQ(sent_info.size(), 1U);
    const CameraInfo& scaled = sent_info.front();
    EXPECT_EQ(scaled.width, 320U);
    EXPECT_EQ(scaled.height, 240U);
    EXPECT_DOUBLE_EQ(scaled.K[0], info.K[0] * 0.5);  // fx
    EXPECT_DOUBLE_EQ(scaled.K[2], info.K[2] * 0.5);  // cx
    EXPECT_DOUBLE_EQ(scaled.K[4], info.K[4] * 0.5);  // fy
    EXPECT_DOUBLE_EQ(scaled.K[5], info.K[5] * 0.5);  // cy
    EXPECT_DOUBLE_EQ(scaled.P[0], info.P[0] * 0.5);
    EXPECT_DOUBLE_EQ(scaled.P[2], info.P[2] * 0.5);
    EXPECT_DOUBLE_EQ(scaled.P[5], info.P[5] * 0.5);
    EXPECT_DOUBLE_EQ(scaled.P[6], info.P[6] * 0.5);
    EXPECT_EQ(scaled.D, info.D);  // the distortion does not scale
    EXPECT_EQ(scaled.header.stamp.secs, 5);  // the stamp of the image
}

TEST(ResizeStep, AnImageBeforeTheFirstCameraInfoIsDropped)
{
    Rig<image_proc_nodes::ResizeNode> rig(RESIZE_TEST_CONFIG);
    rig.harness->deliver(rig.node->image, std::vector<Image>{makeImage(1)}, Time::fromNanos(kStart));
    rig.harness->step(*rig.node, stepAt(kStart + 10 * kMilli));
    EXPECT_TRUE(rig.harness->sent(rig.node->image_out).empty());
    EXPECT_TRUE(rig.harness->sent(rig.node->camera_info_out).empty());
}
