// The camera chain over the slice of the Isuzu bag: the JPEG images of the three cameras through the decompressor, the rectification and the
// resizing, each node on its own harness with the parameter file of the system (config/), the output of one the input of the next. What the
// stages send is checked against OpenCV on the same bytes: the decoding of the JPEG, the maps of the calibration the bag sends with the
// images, the resizing.

#include "autoware_image_transport_decompressor/image_transport_decompressor_node.h"
#include "image_proc/image_mat.h"
#include "image_proc_nodes/rectify_node.h"
#include "image_proc_nodes/resize_node.h"
#include "replay_support.h"

#include <opencv2/calib3d.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>

#include <array>
#include <string>

namespace {

using autoware_test::stepAt;
using hypha::testing::McapReplay;
using hypha::testing::StepHarness;
using sensor_msgs::CameraInfo;
using sensor_msgs::CompressedImage;
using sensor_msgs::Image;

constexpr int64_t kStart = 1'656'075'306'000'000'000LL;
constexpr int64_t kFrame = 100'000'000;

std::string topicOf(int camera, const char* what)
{
    return "/lucid_vision/camera_" + std::to_string(camera) + "/" + what;
}

std::vector<CompressedImage> compressedImages(int camera)
{
    std::vector<CompressedImage> out;
    McapReplay reader(autoware_test::kFixture, hypha::Hz(10.0));
    for (const auto& item : reader.read<CompressedImage>(topicOf(camera, "raw_image/compressed"))) {
        out.push_back(item.message);
    }
    return out;
}

CameraInfo calibrationOf(int camera)
{
    McapReplay reader(autoware_test::kFixture, hypha::Hz(10.0));
    return reader.read<CameraInfo>(topicOf(camera, "camera_info")).front().message;
}

std::vector<Image> decompress(const std::vector<CompressedImage>& images)
{
    hypha::testing::Bus session("autoware_replay_decompressor", autoware_test::config("camera_top_decompressor.toml"));
    autoware_image_transport_decompressor::ImageTransportDecompressorNode node;
    StepHarness harness(node);
    std::vector<Image> out;
    int64_t at = kStart;
    for (const CompressedImage& image : images) {
        harness.deliver(node.input, std::vector<CompressedImage>{image}, hypha::Time::fromNanos(at));
        harness.step(node, stepAt(at + 5'000'000));
        for (const Image& result : harness.sent(node.output)) {
            out.push_back(result);
        }
        at += kFrame;
    }
    return out;
}

std::vector<Image> rectify(const std::vector<Image>& images, const CameraInfo& info)
{
    hypha::testing::Bus session("autoware_replay_rectify", autoware_test::config("camera_top_rectify.toml"));
    image_proc_nodes::RectifyNode node;
    StepHarness harness(node);
    harness.deliver(node.camera_info, info, hypha::Time::fromNanos(kStart));
    std::vector<Image> out;
    int64_t at = kStart;
    for (const Image& image : images) {
        harness.deliver(node.image, std::vector<Image>{image}, hypha::Time::fromNanos(at));
        harness.step(node, stepAt(at + 5'000'000));
        for (const Image& result : harness.sent(node.image_rect)) {
            out.push_back(result);
        }
        at += kFrame;
    }
    return out;
}

struct Resized
{
    std::vector<Image> images;
    std::vector<CameraInfo> infos;
};

Resized resize(const std::vector<Image>& images, const CameraInfo& info)
{
    hypha::testing::Bus session("autoware_replay_resize", autoware_test::config("camera_top_resize.toml"));
    image_proc_nodes::ResizeNode node;
    StepHarness harness(node);
    harness.deliver(node.camera_info, info, hypha::Time::fromNanos(kStart));
    Resized out;
    int64_t at = kStart;
    for (const Image& image : images) {
        harness.deliver(node.image, std::vector<Image>{image}, hypha::Time::fromNanos(at));
        harness.step(node, stepAt(at + 5'000'000));
        for (const Image& result : harness.sent(node.image_out)) {
            out.images.push_back(result);
        }
        for (const CameraInfo& result : harness.sent(node.camera_info_out)) {
            out.infos.push_back(result);
        }
        at += kFrame;
    }
    return out;
}

}  // namespace

TEST(CameraReplay, EachCameraOfTheSliceGoesThroughTheChainAsOpenCvDoesIt)
{
    constexpr std::array<size_t, 3> kFrames = {7, 6, 7};  // the frames of camera_0, camera_1 and camera_2 of the slice
    for (int camera = 0; camera < 3; ++camera) {
        SCOPED_TRACE("camera_" + std::to_string(camera));
        const std::vector<CompressedImage> compressed = compressedImages(camera);
        ASSERT_EQ(compressed.size(), kFrames[camera]);
        const CameraInfo info = calibrationOf(camera);
        ASSERT_GT(info.K[0], 0.0);

        // the decompressor: the rows of the JPEG as OpenCV decodes the same bytes, in the frame and with the stamp of the camera
        const std::vector<Image> raw = decompress(compressed);
        ASSERT_EQ(raw.size(), compressed.size());
        for (size_t i = 0; i < raw.size(); ++i) {
            const cv::Mat decoded = cv::imdecode(cv::Mat(1, static_cast<int>(compressed[i].data.size()), CV_8UC1,
                                                         const_cast<uint8_t*>(compressed[i].data.data())),
                                                 cv::IMREAD_COLOR);
            ASSERT_FALSE(decoded.empty());
            EXPECT_EQ(raw[i].width, 720U);
            EXPECT_EQ(raw[i].height, 465U);
            EXPECT_EQ(raw[i].encoding, "bgr8");
            EXPECT_EQ(raw[i].header.frame_id, compressed[i].header.frame_id);
            EXPECT_EQ(raw[i].header.stamp.secs, compressed[i].header.stamp.secs);
            EXPECT_EQ(raw[i].header.stamp.nsecs, compressed[i].header.stamp.nsecs);
            EXPECT_EQ(cv::norm(image_proc::matOf(raw[i]), decoded, cv::NORM_INF), 0.0) << "frame " << i;
        }

        // the rectification: the maps of the calibration of the bag, applied by OpenCV to the same rows
        const std::vector<Image> rect = rectify(raw, info);
        ASSERT_EQ(rect.size(), raw.size());
        const cv::Mat camera_matrix(3, 3, CV_64F, const_cast<double*>(info.K.data()));
        const cv::Mat distortion(1, static_cast<int>(info.D.size()), CV_64F, const_cast<double*>(info.D.data()));
        const cv::Mat rotation(3, 3, CV_64F, const_cast<double*>(info.R.data()));
        const cv::Mat projection(3, 4, CV_64F, const_cast<double*>(info.P.data()));
        cv::Mat mapx, mapy;
        cv::initUndistortRectifyMap(camera_matrix, distortion, rotation, projection.colRange(0, 3),
                                    cv::Size(static_cast<int>(info.width), static_cast<int>(info.height)), CV_16SC2, mapx, mapy);
        for (size_t i = 0; i < rect.size(); ++i) {
            cv::Mat expected;
            cv::remap(image_proc::matOf(raw[i]), expected, mapx, mapy, cv::INTER_LINEAR);
            EXPECT_EQ(cv::norm(image_proc::matOf(rect[i]), expected, cv::NORM_INF), 0.0) << "frame " << i;
            // the lens distortion (k1 about -0.28) is gone: the picture moved at the edges, by more than the noise of a JPEG
            EXPECT_GT(cv::norm(image_proc::matOf(rect[i]), image_proc::matOf(raw[i]), cv::NORM_INF), 60.0) << "frame " << i;
            EXPECT_EQ(rect[i].header.stamp.nsecs, raw[i].header.stamp.nsecs);
        }

        // the resizing to half, with the camera info scaled with it
        const Resized small = resize(rect, info);
        ASSERT_EQ(small.images.size(), rect.size());
        ASSERT_EQ(small.infos.size(), rect.size());
        for (size_t i = 0; i < small.images.size(); ++i) {
            cv::Mat expected;
            cv::resize(image_proc::matOf(rect[i]), expected, cv::Size(0, 0), 0.5, 0.5, cv::INTER_LINEAR);
            EXPECT_EQ(small.images[i].width, 360U);
            EXPECT_EQ(small.images[i].height, 232U);
            EXPECT_EQ(cv::norm(image_proc::matOf(small.images[i]), expected, cv::NORM_INF), 0.0) << "frame " << i;
            EXPECT_DOUBLE_EQ(small.infos[i].K[0], info.K[0] * 0.5);
            EXPECT_DOUBLE_EQ(small.infos[i].K[5], info.K[5] * 0.5);
            EXPECT_EQ(small.infos[i].width, 360U);
        }
    }
}
