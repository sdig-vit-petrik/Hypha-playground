// The detector with the real weights (the official COCO yolox_tiny.onnx, from scripts/fetch-vendor.sh) on the test image of upstream:
// a street with a white truck, a red container truck, a car and pedestrians. The boxes are looked for where the objects are
// in the picture, with a margin: another build of OpenCV's dnn module changes the scores in the third digit.

#include "autoware_yolox/yolox_detector.h"

#include <opencv2/imgcodecs.hpp>

#include <gtest/gtest.h>

#include <algorithm>
#include <filesystem>

namespace {

using autoware::tensorrt_yolox::Object;

// COCO ids of the classes the picture has
constexpr int kPerson = 0;
constexpr int kCar = 2;
constexpr int kTruck = 7;

autoware_yolox::DetectorConfig config()
{
    autoware_yolox::DetectorConfig config;
    config.model_path = YOLOX_MODEL;
    config.roi_labels = autoware::tensorrt_yolox::load_label_maps(YOLOX_LABELS, YOLOX_REMAP, "");
    return config;
}

float iou(const Object& a, const cv::Rect& b)
{
    const cv::Rect box(a.x_offset, a.y_offset, a.width, a.height);
    const float inter = static_cast<float>((box & b).area());
    return inter / static_cast<float>(box.area() + b.area() - static_cast<int>(inter));
}

/// The best IoU with @p expected among the objects of @p type.
float best(const autoware::tensorrt_yolox::ObjectArray& objects, int type, const cv::Rect& expected)
{
    float best = 0.0F;
    for (const Object& object : objects) {
        if (object.type == type) {
            best = std::max(best, iou(object, expected));
        }
    }
    return best;
}

}  // namespace

TEST(YoloXDetector, FindsTheVehiclesAndThePeopleOfTheTestImage)
{
    ASSERT_TRUE(std::filesystem::exists(YOLOX_MODEL)) << YOLOX_MODEL << " is missing: run scripts/fetch-vendor.sh";
    autoware_yolox::Detector detector(config());
    const cv::Mat image = cv::imread(YOLOX_TEST_IMAGE, cv::IMREAD_COLOR);
    ASSERT_FALSE(image.empty());
    ASSERT_EQ(image.cols, 1280);

    const autoware::tensorrt_yolox::ObjectArray objects = detector.detect(image);
    EXPECT_GT(best(objects, kTruck, cv::Rect(565, 315, 240, 150)), 0.6F) << "the white truck";
    EXPECT_GT(best(objects, kTruck, cv::Rect(0, 283, 210, 160)), 0.6F) << "the red container truck at the left edge";
    EXPECT_GT(best(objects, kCar, cv::Rect(347, 378, 53, 35)), 0.5F) << "the car";
    EXPECT_GT(best(objects, kPerson, cv::Rect(563, 405, 40, 88)), 0.5F) << "the pedestrian on the crossing";
    // the boxes are in the pixels of the image, and the objects are strongest first
    for (size_t i = 0; i < objects.size(); ++i) {
        EXPECT_GE(objects[i].x_offset, 0);
        EXPECT_GE(objects[i].y_offset, 0);
        EXPECT_LE(objects[i].x_offset + objects[i].width, image.cols);
        EXPECT_LE(objects[i].y_offset + objects[i].height, image.rows);
        EXPECT_GT(objects[i].score, 0.35F);
        if (i > 0) {
            EXPECT_GE(objects[i - 1].score, objects[i].score);
        }
    }
}

TEST(YoloXDetector, ABlankImageHasNothing)
{
    autoware_yolox::Detector detector(config());
    EXPECT_TRUE(detector.detect(cv::Mat(480, 640, CV_8UC3, cv::Scalar(128, 128, 128))).empty());
}

TEST(YoloXDetector, AModelThatIsNoFileIsRefused)
{
    autoware_yolox::DetectorConfig bad = config();
    bad.model_path = "/no/such/model.onnx";
    EXPECT_THROW(autoware_yolox::Detector detector(bad), std::runtime_error);
}
