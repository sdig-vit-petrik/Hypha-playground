// The node, in the process of the test, against the test double of the Arena API, with a Hypha
// node of the test beside it: what the node publishes for what the camera sends, and how it
// behaves when the camera does not answer, is removed and comes back, or is waited for at the
// stop. Each case is a process of its own (a process reads one parameter file).

#include <gtest/gtest.h>

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>

#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>

#include <chrono>
#include <thread>

#include "arena_camera/arena_camera_node.h"
#include "config_file.h"
#include "fake_arena.h"
#include "server_tables.h"

namespace {

using namespace std::chrono_literals;
using fake_arena::Camera;

constexpr const char* kImageTopic = "/arena_camera_node/image_raw";
constexpr const char* kInfoTopic = "/arena_camera_node/camera_info";

double seconds(const hypha_msgs::RosTime& stamp)
{
    return static_cast<double>(stamp.secs) + static_cast<double>(stamp.nsecs) * 1e-9;
}

struct Received
{
    void onImage(const hypha::testing::MessagePtr<sensor_msgs::Image>& image) { this->images.push_back(*image); }
    void onInfo(const hypha::testing::MessagePtr<sensor_msgs::CameraInfo>& info) { this->infos.push_back(*info); }

    std::vector<sensor_msgs::Image>      images;
    std::vector<sensor_msgs::CameraInfo> infos;
};

class NodeTest : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        fake_arena::Settings settings;
        settings.max_frame_rate = 100.0;
        Camera::instance().reset(settings);
    }

    // The parameter file of the test, with @p extra after the keys that every case has.
    void join(const std::string& extra = "", const std::string& tables = "")
    {
        const std::string path = writeConfig(
            "node",
            "frame_rate = 20.0\nimage_max_bytes = 400000\n" + extra
                + "\n[node]\nname = \"arena_camera_node\"\n"
                  "[ports.outputs.image_raw]\ntopic = \"~/image_raw\"\n"
                  "[ports.outputs.camera_info]\ntopic = \"~/camera_info\"\n" + kServerTables + tables
        );
        this->bus = std::make_unique<hypha::testing::Bus>("arena_camera_test", path);
    }

    // Starts the node; setup() and started() are what runNode calls.
    void start()
    {
        this->node = std::make_unique<arena_camera::ArenaCameraNode>();
        this->node->setup();
        const auto begun = this->node->start();
        ASSERT_TRUE(begun.has_value()) << begun.error();
        this->node->started();
    }

    // Subscribes to both topics, as a viewer does.
    void listen()
    {
        this->image = this->bus->subscribe<sensor_msgs::Image>(
            hypha::Topic{kImageTopic}, hypha::bind<&Received::onImage>(this->received)
        );
        this->info = this->bus->subscribe<sensor_msgs::CameraInfo>(
            hypha::Topic{kInfoTopic}, hypha::bind<&Received::onInfo>(this->received)
        );
    }

    void pump(double seconds)
    {
        EXPECT_TRUE(this->bus->runFor(hypha::Duration::fromSeconds(seconds)).ok());
    }

    // Pumps until @p done, up to @p seconds.
    template <typename Done>
    bool pumpUntil(double seconds, Done done)
    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
        while (!done() && std::chrono::steady_clock::now() < deadline) {
            this->pump(0.02);
        }
        return done();
    }

    Received                                     received;
    std::unique_ptr<hypha::testing::Bus>                 bus;
    std::unique_ptr<arena_camera::ArenaCameraNode> node;
    hypha::testing::Subscriber<sensor_msgs::Image>        image;
    hypha::testing::Subscriber<sensor_msgs::CameraInfo>   info;
};

}  // namespace

TEST_F(NodeTest, ImageAndCameraInfoArriveWithEqualStamps)
{
    this->join();
    this->listen();
    this->start();
    this->pump(1.2);

    ASSERT_GE(this->received.images.size(), 15U);
    ASSERT_EQ(this->received.infos.size(), this->received.images.size());
    uint64_t previous_frame = 1;
    double   previous_stamp = 0.0;
    for (std::size_t index = 0; index < this->received.images.size(); ++index) {
        const sensor_msgs::Image&      image = this->received.images[index];
        const sensor_msgs::CameraInfo& info = this->received.infos[index];

        EXPECT_EQ(image.header.stamp.secs, info.header.stamp.secs) << index;
        EXPECT_EQ(image.header.stamp.nsecs, info.header.stamp.nsecs) << index;
        EXPECT_GT(seconds(image.header.stamp), previous_stamp) << index;
        previous_stamp = seconds(image.header.stamp);

        EXPECT_EQ(image.header.frame_id, "arena_camera");
        EXPECT_EQ(image.encoding, "mono8");
        EXPECT_EQ(image.width, 640U);
        EXPECT_EQ(image.height, 480U);
        EXPECT_EQ(image.step, 640U);
        ASSERT_EQ(image.data.size(), 640U * 480U);
        const uint64_t frame = fake_arena::frameOf(image.data.data());
        EXPECT_EQ(frame, previous_frame + 1) << "no image missing";
        previous_frame = frame;
        EXPECT_EQ(image.data[12345], fake_arena::expectedByte(frame, 12345, image.data.size()));

        EXPECT_EQ(info.header.frame_id, "arena_camera");
        EXPECT_EQ(info.width, image.width);
        EXPECT_EQ(info.height, image.height);
        EXPECT_EQ(info.distortion_model, "");
        EXPECT_EQ(info.D, std::vector<double>(5, 0.0));
        EXPECT_EQ(info.K, (std::array<double, 9>{}));
        EXPECT_EQ(info.R, (std::array<double, 9>{}));
        EXPECT_EQ(info.P, (std::array<double, 12>{}));
        EXPECT_EQ(info.binning_x, 0U);
        EXPECT_EQ(info.roi.width, 0U);
    }
}

TEST_F(NodeTest, TheRateIsTheFrameRate)
{
    this->join();
    this->listen();
    this->start();
    this->pump(2.0);

    // 20 Hz for 2 s, less the time it took to start.
    EXPECT_GE(this->received.images.size(), 30U);
    EXPECT_LE(this->received.images.size(), 42U);
}

TEST_F(NodeTest, NothingIsGrabbedWhileNobodyListens)
{
    this->join();
    this->start();
    this->pump(0.7);
    EXPECT_EQ(Camera::instance().triggers(), 1U) << "only the first image of the start";

    this->listen();
    EXPECT_TRUE(this->pumpUntil(2.0, [this] { return this->received.images.size() >= 5; }));
    EXPECT_GE(Camera::instance().triggers(), 6U);
}

TEST_F(NodeTest, TheCalibrationIsTheCameraInfo)
{
    writeFile("front_camera.toml", R"(image_width = 800
image_height = 600
camera_name = "front"
distortion_model = "plumb_bob"
distortion_coefficients = [0.1, -0.2, 0.001, 0.002, 0.3]
camera_matrix = [500.0, 0.0, 320.0, 0.0, 501.0, 240.0, 0.0, 0.0, 1.0]
rectification_matrix = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
projection_matrix = [500.0, 0.0, 320.0, 0.0, 0.0, 501.0, 240.0, 0.0, 0.0, 0.0, 1.0, 0.0]
)");
    this->join("camera_frame = \"front\"\ncamera_info_url = \"front_camera.toml\"\n");
    this->listen();
    this->start();
    ASSERT_TRUE(this->pumpUntil(3.0, [this] { return this->received.infos.size() >= 3; }));

    const sensor_msgs::CameraInfo& info = this->received.infos.back();
    EXPECT_EQ(info.header.frame_id, "front");
    EXPECT_EQ(this->received.images.back().header.frame_id, "front");
    EXPECT_EQ(info.width, 800U);
    EXPECT_EQ(info.height, 600U);
    EXPECT_EQ(info.distortion_model, "plumb_bob");
    EXPECT_DOUBLE_EQ(info.K[0], 500.0);
    EXPECT_DOUBLE_EQ(info.K[4], 501.0);
    EXPECT_DOUBLE_EQ(info.D[4], 0.3);
    EXPECT_DOUBLE_EQ(info.P[2], 320.0);
    EXPECT_EQ(this->received.images.back().header.stamp.nsecs, info.header.stamp.nsecs);
}

TEST_F(NodeTest, ACameraThatSendsNothingForAWhileIsWaitedForAndThenServed)
{
    this->join("grab_timeout_ms = 200");
    this->listen();
    this->start();
    ASSERT_TRUE(this->pumpUntil(2.0, [this] { return this->received.images.size() >= 3; }));

    Camera::instance().stall(true);
    this->pump(0.1);
    const std::size_t before = this->received.images.size();
    this->pump(0.8);  // grabs that time out: "did not get image"
    EXPECT_LE(this->received.images.size(), before + 1);

    Camera::instance().stall(false);
    EXPECT_TRUE(this->pumpUntil(3.0, [&] { return this->received.images.size() >= before + 5; }));
}

// A camera that is removed is closed, waited for, and started again with every setting written again.
TEST_F(NodeTest, ARemovedCameraComesBack)
{
    this->join("exposure = 20000.0");
    this->listen();
    this->start();
    ASSERT_TRUE(this->pumpUntil(2.0, [this] { return this->received.images.size() >= 3; }));

    Camera::instance().unplug();
    Camera::instance().clearWrites();
    EXPECT_TRUE(this->pumpUntil(2.0, [] { return Camera::instance().openDevices() == 0; }));
    EXPECT_EQ(Camera::instance().openSystems(), 0U);
    const std::size_t at_removal = this->received.images.size();
    this->pump(0.3);
    EXPECT_EQ(this->received.images.size(), at_removal);

    Camera::instance().plug();
    EXPECT_TRUE(this->pumpUntil(6.0, [&] { return this->received.images.size() >= at_removal + 3; }));

    const std::vector<std::string> writes = Camera::instance().writes();
    const auto position = [&](const std::string& write) {
        return std::find(writes.begin(), writes.end(), write) - writes.begin();
    };
    ASSERT_NE(position("TriggerMode=On"), static_cast<long>(writes.size()));
    EXPECT_LT(position("TriggerMode=On"), position("ExposureTime=20000"));
    EXPECT_LT(position("ExposureTime=20000"), position("StartStream"));
}

TEST_F(NodeTest, TheNodeStopsPromptlyWhileTheCameraSendsNothing)
{
    this->join("grab_timeout_ms = 5000");
    this->listen();
    this->start();
    ASSERT_TRUE(this->pumpUntil(2.0, [this] { return this->received.images.size() >= 3; }));

    Camera::instance().stall(true);
    this->pump(0.3);  // the worker is in its wait for an image

    const auto start = std::chrono::steady_clock::now();
    this->node.reset();
    EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(), 0.5);
    EXPECT_EQ(Camera::instance().openDevices(), 0U);
    EXPECT_EQ(Camera::instance().openSystems(), 0U);
}

TEST_F(NodeTest, TheNodeStopsPromptlyWhileItWaitsForACamera)
{
    Camera::instance().unplug();
    this->join();
    this->start();
    this->pump(0.4);

    const auto start = std::chrono::steady_clock::now();
    this->node.reset();
    EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(), 0.5);
    EXPECT_EQ(Camera::instance().openSystems(), 0U);
}

TEST_F(NodeTest, ACameraThatAppearsAfterTheStartIsServed)
{
    Camera::instance().unplug();
    this->join();
    this->listen();
    this->start();
    this->pump(0.5);
    EXPECT_TRUE(this->received.images.empty());

    Camera::instance().plug();
    EXPECT_TRUE(this->pumpUntil(5.0, [this] { return this->received.images.size() >= 3; }));
}
