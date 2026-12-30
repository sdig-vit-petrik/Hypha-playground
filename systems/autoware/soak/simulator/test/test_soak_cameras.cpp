// The pictures: a box is where the camera info and the static transform say, in front of what it hides, and where the lidar has its points.

#include "rig.h"

#include "soak_simulator/soak_cameras.h"

#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <format>
#include <fstream>
#include <numbers>
#include <optional>
#include <vector>

namespace {

using soak_simulator::Box;
using soak_simulator::Camera;
using soak_simulator::GroundView;
using soak_simulator::LidarPoint;
using soak_simulator::Look;
using soak_simulator::Paint;
using soak_simulator::SoakCameras;

const cv::Vec3b kRed{0, 0, 200};
const cv::Vec3b kGreen{0, 200, 0};

Camera::Parameters plain()
{
    return {1.0, 0.0, 2.0, 0.0, 1280, 720, 900.0, -0.1, 0.01, 80.0};
}

/// The pixel of a point in the optical frame, with the distortion of the plumb bob model; nothing outside of the picture.
std::optional<cv::Point> pixelOf(const sensor_msgs::CameraInfo& info, double x, double y, double z)
{
    if (z < 0.5) {
        return std::nullopt;
    }
    const double squared = (x * x + y * y) / (z * z);
    if (squared > 0.8) {
        return std::nullopt;  // beyond the corners, where the model turns back
    }
    const double    scale = 1.0 + squared * (info.D[0] + squared * info.D[1]);
    const cv::Point pixel(static_cast<int>(std::lround(info.K[0] * x / z * scale + info.K[2])), static_cast<int>(std::lround(info.K[4] * y / z * scale + info.K[5])));
    return pixel.inside({0, 0, static_cast<int>(info.width), static_cast<int>(info.height)}) ? std::optional(pixel) : std::nullopt;
}

/// The same for a point in base_link and the camera of plain().
cv::Vec3b seenAt(const cv::Mat& picture, double x, double y, double z)
{
    sensor_msgs::CameraInfo info;
    info.width = 1280;
    info.height = 720;
    info.D = {-0.1, 0.01, 0.0, 0.0, 0.0};
    info.K = {900.0, 0.0, 639.5, 0.0, 900.0, 359.5, 0.0, 0.0, 1.0};
    const auto pixel = pixelOf(info, -y, 2.0 - z, x - 1.0);
    EXPECT_TRUE(pixel.has_value()) << x << ", " << y << ", " << z;
    return picture.at<cv::Vec3b>(pixel.value_or(cv::Point(0, 0)));
}

bool red(const cv::Vec3b& c) { return c[2] > c[1] + 40 && c[2] > c[0] + 40; }
bool green(const cv::Vec3b& c) { return c[1] > c[2] + 40 && c[1] > c[0] + 40; }

}  // namespace

TEST(Camera, ABoxIsWhereTheCalibrationSays)
{
    Camera                       camera(plain());
    const std::vector<Box>       boxes{{21.0, 4.0, 0.3, 4.0, 2.0, 1.5, 0}, {11.0, -5.0, 0.0, 1.0, 1.0, 3.0, 0, 2.2}};
    const std::vector<Paint>     paints{{kRed, Look::PLAIN}, {kGreen, Look::PLAIN}};
    const cv::Mat&               picture = camera.draw(GroundView(), boxes, paints);
    ASSERT_EQ(picture.size(), cv::Size(1280, 720));
    // the near end of the first, turned by 0.3 rad: its middle, and past its edges
    const double x = 21.0 - 2.0 * std::cos(0.3);
    const double y = 4.0 - 2.0 * std::sin(0.3);
    EXPECT_TRUE(red(seenAt(picture, x, y, 0.75)));
    EXPECT_TRUE(red(seenAt(picture, x, y, 1.4)));
    EXPECT_FALSE(red(seenAt(picture, x, y - 1.2, 0.75)));
    EXPECT_FALSE(red(seenAt(picture, x, y, 2.4)));
    EXPECT_FALSE(red(seenAt(picture, x, y, -0.15)));
    // the second hangs in the air, near the corner of the picture where the distortion is largest: 11 pixels
    EXPECT_TRUE(green(seenAt(picture, 10.5, -5.0, 2.6)));
    EXPECT_TRUE(green(seenAt(picture, 10.5, -4.55, 2.95)));
    EXPECT_TRUE(green(seenAt(picture, 10.5, -5.45, 2.25)));
    EXPECT_TRUE(green(seenAt(picture, 11.5, -4.55, 2.6)));  // its side is seen too, up to the far edge
    EXPECT_FALSE(green(seenAt(picture, 11.5, -4.42, 2.6)));
    EXPECT_FALSE(green(seenAt(picture, 10.5, -5.55, 2.6)));
    EXPECT_FALSE(green(seenAt(picture, 10.5, -5.0, 2.12)));
}

TEST(Camera, WhatStandsInFrontHidesWhatIsBehindAlsoWhenThatIsNearerSomewhereElse)
{
    // a long front whose near end is closer than the car, and the car before its far end
    Camera                       camera(plain());
    const std::vector<Box>       boxes{{31.0, 6.0, 0.0, 50.0, 1.0, 8.0, 0}, {31.0, 4.0, 0.0, 4.0, 1.8, 1.5, 0}};
    const std::vector<Paint>     paints{{kGreen, Look::HOUSE}, {kRed, Look::PLAIN}};
    const cv::Mat&               picture = camera.draw(GroundView(), boxes, paints);
    EXPECT_TRUE(red(seenAt(picture, 29.0, 4.0, 0.8)));
    EXPECT_TRUE(green(seenAt(picture, 31.0, 5.5, 3.0)));
    EXPECT_TRUE(green(seenAt(picture, 12.0, 5.5, 1.0)));
}

TEST(Camera, AVehicleShowsItsTailAndItsFaceAndAHouseItsWindows)
{
    // two cars ahead, one seen from behind and one from the front, and a house on the left
    Camera                   camera(plain());
    const std::vector<Box>   boxes{{12.0, -2.0, 0.0, 4.4, 1.8, 0.7, 0}, {12.0, 2.0, std::numbers::pi, 4.4, 1.8, 0.7, 0}, {30.0, 12.0, 0.0, 12.0, 8.0, 9.0, 0}};
    const std::vector<Paint> paints{{kGreen, Look::BODY}, {kGreen, Look::BODY}, {kRed, Look::HOUSE}};
    const cv::Mat&           picture = camera.draw(GroundView(), boxes, paints);
    EXPECT_TRUE(red(seenAt(picture, 9.8, -2.75, 0.52)));
    EXPECT_TRUE(green(seenAt(picture, 9.8, -2.4, 0.6)));
    const cv::Vec3b light = seenAt(picture, 9.8, 2.75, 0.52);
    EXPECT_GT(std::min({light[0], light[1], light[2]}), 150);
    size_t walls = 0;
    size_t windows = 0;
    for (double y = 8.5; y < 15.5; y += 0.1) {
        const cv::Vec3b seen = seenAt(picture, 24.0, y, 7.2);
        (seen[2] > 100 ? walls : windows) += 1;  // a window is dark
    }
    EXPECT_GT(walls, 20U);
    EXPECT_GT(windows, 20U);
}

TEST(Camera, WhatMakesNoCameraIsRefused)
{
    const auto refused = [](auto change) {
        Camera::Parameters p = plain();
        change(p);
        EXPECT_THROW(Camera{p}, std::invalid_argument);
    };
    refused([](auto& p) { p.width = 0; });
    refused([](auto& p) { p.height = 721; });
    refused([](auto& p) { p.focal = 0.0; });
    refused([](auto& p) { p.z = 0.0; });
    refused([](auto& p) { p.k1 = -0.5; });
}

TEST(SoakCameras, ThePicturesOfOneTimeAreTheSameInEveryRunAndEveryRound)
{
    const auto picturesAt = [](int64_t t) {
        Process<SoakCameras>              cameras(fileOf("soak_cameras", kCity));
        std::vector<std::vector<uint8_t>> pictures;
        cameras.step(t);
        for (SoakCameras::Unit& unit : cameras.node.cameras()) {
            pictures.push_back(cameras.harness.sent(unit.image).at(0).data);
        }
        return pictures;
    };
    const auto first = picturesAt(100 * kSecond);
    EXPECT_EQ(picturesAt(100 * kSecond), first);
    EXPECT_EQ(picturesAt(700 * kSecond), first);
    EXPECT_NE(picturesAt(101 * kSecond), first);
}

/// A folder with a picture of one colour for each beat of a round, of which the colour tells the number, and the parameter file that names it.
struct Folder
{
    /// The open road repeats after 90 s: at 0.5 Hz these are 45 pictures of each of the three cameras.
    static constexpr int BEATS = 45;

    explicit Folder(cv::Size size = {1280, 720})
    {
        std::filesystem::remove_all(path);
        std::filesystem::create_directories(path);
        for (int beat = 0; beat < BEATS; ++beat) {
            for (int camera = 0; camera < 3; ++camera) {
                cv::imwrite(file(camera, beat), cv::Mat(size, CV_8UC3, cv::Scalar(5.0 * beat, 80.0 * camera, 0.0)));
            }
        }
        hypha::ConfigContext        context(configuration());
        const soak_simulator::World world = soak_simulator::readWorld();
        std::ofstream(path / "scene.txt") << std::format("{:016x}\n", sceneId(world, readCameraSet(world)));
    }

    std::string file(int camera, int beat) const { return path / std::format("{}_{:05}.jpg", std::array{"top", "left", "right"}[static_cast<size_t>(camera)], beat); }
    std::string configuration(const std::string& more = {}) const
    {
        return fileOf("soak_cameras", kOpenRoad, {"rate_hz = 2.0", "rate_hz = 0.5\npictures = \"" + path.string() + "\"\n" + more});
    }

    std::filesystem::path path = std::filesystem::path(SOAK_SIMULATOR_TEST_DIR) / "pictures" / testing::UnitTest::GetInstance()->current_test_info()->name();
};

TEST(SoakCameras, RenderedPicturesAreSentInTheirOrderRoundAfterRound)
{
    const Folder         folder;
    Process<SoakCameras> cameras(folder.configuration());
    for (const int64_t beat : {0, 1, 44, 45, 46, 134, 135}) {
        cameras.step(beat * 2 * kSecond + 3 * kMilli);  // a step that is a little late
        int camera = 0;
        for (SoakCameras::Unit& unit : cameras.node.cameras()) {
            const auto images = cameras.harness.sent(unit.image);
            ASSERT_EQ(images.size(), 1U);
            const cv::Vec3b seen = cv::imdecode(images[0].data, cv::IMREAD_COLOR).at<cv::Vec3b>(100, 100);
            EXPECT_NEAR(seen[0], 5 * static_cast<int>(beat % Folder::BEATS), 2) << beat;
            EXPECT_NEAR(seen[1], 80 * camera++, 2) << beat;
        }
    }
}

TEST(SoakCameras, PicturesThatDoNotFitAreRefused)
{
    const Folder folder;
    EXPECT_NO_THROW(Process<SoakCameras>{folder.configuration()});
    const std::string text = textOf(folder.path / "scene.txt");
    const auto        refused = [&] { EXPECT_THROW(Process<SoakCameras>{folder.configuration()}, hypha::ConfigError); };
    std::filesystem::remove(folder.path / "scene.txt");  // not finished
    refused();
    std::ofstream(folder.path / "scene.txt") << "0123456789abcdef\n";  // of another scene
    refused();
    std::ofstream(folder.path / "scene.txt") << text;
    std::filesystem::resize_file(folder.file(2, 44), 0);
    refused();
    const Folder small({640, 360});
    refused();
}

TEST(SoakCameras, TheParameterFileForRenderedPicturesTakesTheFolderFromTheEnvironment)
{
    ASSERT_EQ(setenv("SOAK_PICTURES", "/no/such/pictures", 1), 0);
    try {
        Process<SoakCameras>{SOAK_SIMULATOR_CONFIG "/soak_cameras_rendered.toml"};
        FAIL() << "there are no pictures";
    } catch (const hypha::ConfigError& error) {
        EXPECT_NE(std::string(error.what()).find("/no/such/pictures"), std::string::npos) << error.what();
    }
}

TEST(SoakCameras, AnotherSceneOrAnotherCameraHasAnotherId)
{
    const auto id = [](const std::string& scene, const Change& change = {}) {
        hypha::ConfigContext        context(fileOf("soak_cameras", scene, change));
        const soak_simulator::World world = soak_simulator::readWorld();
        return sceneId(world, readCameraSet(world));
    };
    const uint64_t city = id(kCity);
    EXPECT_EQ(id(kCity), city);
    EXPECT_NE(id(kOpenRoad), city);
    EXPECT_NE(id(kCity, {"rate_hz = 2.0", "rate_hz = 2.5"}), city);
    EXPECT_NE(id(kCity, {"focal = 900.0", "focal = 901.0"}), city);
    EXPECT_NE(id(kCity, {"k1 = -0.1", "k1 = -0.11"}), city);
    EXPECT_NE(id(kCity, {"parked = 0.75", "parked = 0.74"}), city);
    EXPECT_NE(id(kCity, {"pedestrians = 48", "pedestrians = 47"}), city);
    EXPECT_NE(id(kCity, {"hill_height = 1.5", "hill_height = 1.6"}), city);
}

class Cameras : public testing::TestWithParam<const char*>
{
};

INSTANTIATE_TEST_SUITE_P(BothScenes, Cameras, testing::Values(kOpenRoad, kCity),
                         [](const auto& info) { return std::string(info.index == 0 ? "OpenRoad" : "City"); });

TEST_P(Cameras, ThePointsOfTheLidarAreOnWhatThePicturesShow)
{
    Rig                  rig(GetParam());
    Process<SoakCameras> cameras(fileOf("soak_cameras", GetParam()));
    size_t               standing = 0;
    size_t               standing_right = 0;
    size_t               ground = 0;
    size_t               ground_right = 0;
    std::optional<tf2_msgs::TFMessage> tree;
    for (int64_t t = 0; t < 90 * kSecond; t += 9 * kSecond + 500 * kMilli) {
        // The pictures are sent 70 ms after their stamp and the cloud 170 ms, each on its own beat: those of one instant are a tenth of a second apart.
        cameras.step(t);
        rig.step(t + 100 * kMilli);
        if (t == 0) {
            tree = cameras.harness.sent(cameras.node.tf_static).at(0);
            ASSERT_EQ(tree->transforms.size(), 3U);
        }
        const auto clouds = rig.lidar.harness.sent(rig.lidar.node.cloud);
        ASSERT_EQ(clouds.size(), 1U);
        const sensor_msgs::PointCloud2& matching = clouds[0];
        size_t                          index = 0;
        for (SoakCameras::Unit& unit : cameras.node.cameras()) {
            const auto images = cameras.harness.sent(unit.image);
            const auto infos = cameras.harness.sent(unit.camera_info);
            ASSERT_EQ(images.size(), 1U);
            ASSERT_EQ(infos.size(), 1U);
            EXPECT_EQ(images[0].header.stamp.secs, matching.header.stamp.secs);
            EXPECT_EQ(images[0].header.stamp.nsecs, matching.header.stamp.nsecs);
            EXPECT_EQ(images[0].header.frame_id, infos[0].header.frame_id);
            const auto& mount = tree->transforms[index++];
            EXPECT_EQ(mount.header.frame_id, matching.header.frame_id);
            EXPECT_EQ(mount.child_frame_id, images[0].header.frame_id);
            const cv::Mat picture = cv::imdecode(images[0].data, cv::IMREAD_COLOR);
            ASSERT_EQ(picture.size(), cv::Size(1280, 720));

            // the rotation of the transform, the other way: from base_link into the picture
            const auto&  q = mount.transform.rotation;
            const double r[3][3] = {{1 - 2 * (q.y * q.y + q.z * q.z), 2 * (q.x * q.y + q.z * q.w), 2 * (q.x * q.z - q.y * q.w)},
                                    {2 * (q.x * q.y - q.z * q.w), 1 - 2 * (q.x * q.x + q.z * q.z), 2 * (q.y * q.z + q.x * q.w)},
                                    {2 * (q.x * q.z + q.y * q.w), 2 * (q.y * q.z - q.x * q.w), 1 - 2 * (q.x * q.x + q.y * q.y)}};
            for (size_t i = 0; i < matching.data.size() / sizeof(LidarPoint); i += 37) {
                LidarPoint point;
                std::memcpy(&point, matching.data.data() + i * sizeof(point), sizeof(point));
                const double d[3] = {point.x - mount.transform.translation.x, point.y - mount.transform.translation.y, point.z - mount.transform.translation.z};
                const auto   along = [&](int row) { return r[row][0] * d[0] + r[row][1] * d[1] + r[row][2] * d[2]; };
                const auto   pixel = pixelOf(infos[0], along(0), along(1), along(2));
                if (!pixel.has_value()) {
                    continue;
                }
                const cv::Vec3b seen = picture.at<cv::Vec3b>(*pixel);
                // the road is grey and only gets paler and bluer with the distance; its three values rise in step
                const bool road = std::abs(int{seen[0]} - int{seen[2]}) < 32 && seen[0] >= seen[2] && seen[1] > 80 && seen[1] < 150;
                if (point.intensity == soak_simulator::Lidar::GROUND_INTENSITY) {
                    ++ground;
                    ground_right += road ? 1 : 0;
                } else {
                    ++standing;
                    standing_right += road ? 0 : 1;
                }
            }
        }
    }
    // Not all: the lidar stands higher and beside the cameras, so it looks past an edge that hides a thing from them.
    EXPECT_GT(ground, 5'000U);
    EXPECT_GT(standing, 1'000U);
    EXPECT_GT(ground_right, ground * 95 / 100) << ground;
    EXPECT_GT(standing_right, standing * 90 / 100) << standing;
}
