// The node without a bus: hypha::testing::StepHarness runs YoloXNode::step() on the test image of upstream with the shipped parameter
// file (the paths made absolute by CMake).

#include <hypha/hypha.h>
#include <hypha/testing.h>

#include "autoware_yolox/yolox_node.h"

#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <gtest/gtest.h>

#include <filesystem>
#include <memory>

namespace {

using autoware_yolox::YoloXNode;
using hypha::Time;
using Image = YoloXNode::Image;
using Objects = YoloXNode::Objects;

constexpr int64_t kMilli = 1'000'000;
constexpr int64_t kStart = 20'000 * kMilli;

hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

Image imageOf(const cv::Mat& mat, const char* encoding)
{
    Image image;
    image.header.frame_id = "camera_top/camera_link";
    image.header.stamp.secs = 1656075302;
    image.header.stamp.nsecs = 408662884;
    image.height = static_cast<uint32_t>(mat.rows);
    image.width = static_cast<uint32_t>(mat.cols);
    image.encoding = encoding;
    image.step = static_cast<uint32_t>(mat.cols * mat.elemSize());
    image.data.assign(mat.data, mat.data + mat.total() * mat.elemSize());
    return image;
}

class YoloXStep : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        ASSERT_TRUE(std::filesystem::exists(YOLOX_MODEL)) << YOLOX_MODEL << " is missing: run scripts/fetch-vendor.sh";
        this->configuration = std::make_unique<hypha::ConfigContext>(YOLOX_TEST_CONFIG);
        this->node = std::make_unique<YoloXNode>();
        this->harness = std::make_unique<hypha::testing::StepHarness>(*this->node);
    }

    void TearDown() override
    {
        this->harness.reset();
        this->node.reset();
        this->configuration.reset();
    }

    std::vector<Objects> detect(const Image& image)
    {
        this->harness->deliver(this->node->image, std::vector<Image>{image}, Time::fromNanos(kStart));
        this->harness->step(*this->node, stepAt(kStart + 10 * kMilli));
        return this->harness->sent(this->node->objects);
    }

    std::unique_ptr<hypha::ConfigContext> configuration;
    std::unique_ptr<YoloXNode> node;
    std::unique_ptr<hypha::testing::StepHarness> harness;
};

}  // namespace

TEST_F(YoloXStep, TheTestImageGivesVehiclesAndPeopleAsROIsOfAutowareClasses)
{
    const cv::Mat bgr = cv::imread(YOLOX_TEST_IMAGE, cv::IMREAD_COLOR);
    const std::vector<Objects> sent = this->detect(imageOf(bgr, "bgr8"));
    ASSERT_EQ(sent.size(), 1U);
    const Objects& objects = sent.front();
    // the header of the image
    EXPECT_EQ(objects.header.frame_id, "camera_top/camera_link");
    EXPECT_EQ(objects.header.stamp.secs, 1656075302);
    EXPECT_EQ(objects.header.stamp.nsecs, 408662884);

    // two trucks (2), a car (1) and a pedestrian (7) of the picture, as the ObjectClassification of Autoware
    int trucks = 0, cars = 0, pedestrians = 0;
    for (const auto& object : objects.feature_objects) {
        ASSERT_EQ(object.object.classification.size(), 1U);
        const uint8_t label = object.object.classification.front().label;
        EXPECT_FLOAT_EQ(object.object.classification.front().probability, 1.0F);
        EXPECT_GT(object.object.existence_probability, 0.35F);
        EXPECT_LE(label, 8);  // the traffic lights, signs and benches of COCO are not sent
        EXPECT_LE(object.feature.roi.x_offset + object.feature.roi.width, 1280U);
        EXPECT_LE(object.feature.roi.y_offset + object.feature.roi.height, 827U);
        trucks += label == 2;
        cars += label == 1;
        pedestrians += label == 7;
    }
    EXPECT_EQ(trucks, 2);
    EXPECT_EQ(cars, 1);
    EXPECT_GE(pedestrians, 1);
}

TEST_F(YoloXStep, AnRgbImageGivesTheDetectionsOfTheSameImageInBgr)
{
    const cv::Mat bgr = cv::imread(YOLOX_TEST_IMAGE, cv::IMREAD_COLOR);
    cv::Mat rgb;
    cv::cvtColor(bgr, rgb, cv::COLOR_BGR2RGB);
    const Objects from_bgr = this->detect(imageOf(bgr, "bgr8")).front();
    const Objects from_rgb = this->detect(imageOf(rgb, "rgb8")).front();
    ASSERT_EQ(from_rgb.feature_objects.size(), from_bgr.feature_objects.size());
    for (size_t i = 0; i < from_bgr.feature_objects.size(); ++i) {
        EXPECT_EQ(from_rgb.feature_objects[i].feature.roi.x_offset, from_bgr.feature_objects[i].feature.roi.x_offset);
        EXPECT_EQ(from_rgb.feature_objects[i].object.classification.front().label,
                  from_bgr.feature_objects[i].object.classification.front().label);
    }
}

TEST_F(YoloXStep, AnImageWithNothingGivesAnEmptyList)
{
    const std::vector<Objects> sent = this->detect(imageOf(cv::Mat(480, 640, CV_8UC3, cv::Scalar(128, 128, 128)), "bgr8"));
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_TRUE(sent.front().feature_objects.empty());
}

TEST_F(YoloXStep, AnEncodingOtherThanBgr8AndRgb8SendsNothing)
{
    EXPECT_TRUE(this->detect(imageOf(cv::Mat(480, 640, CV_8UC1, cv::Scalar(128)), "mono8")).empty());
}
