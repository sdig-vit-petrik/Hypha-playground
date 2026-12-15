// The node as a process, on a bus: a subscriber of the test receives what it publishes, and the
// node ends as Ctrl-C ends it. The camera is the test double of the node's own binary, which
// takes its size, format and state from the environment (test/fake_arena/fake_arena.h).

#include <gtest/gtest.h>

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>

#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>

#include <fstream>
#include <sstream>

#include "config_file.h"
#include "server_tables.h"
#include "fake_arena.h"
#include "node_process.h"

namespace {

using namespace std::chrono_literals;

struct Received
{
    void onImage(const hypha::testing::MessagePtr<sensor_msgs::Image>& image) { this->images.push_back(*image); }
    void onInfo(const hypha::testing::MessagePtr<sensor_msgs::CameraInfo>& info) { this->infos.push_back(*info); }

    std::vector<sensor_msgs::Image>      images;
    std::vector<sensor_msgs::CameraInfo> infos;
};

std::string contentsOf(const std::string& path)
{
    std::ifstream file(path);
    std::stringstream contents;
    contents << file.rdbuf();
    return contents.str();
}

class ProcessTest : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        this->bus = std::make_unique<hypha::testing::Bus>("arena_camera_probe");
        this->image = this->bus->subscribe<sensor_msgs::Image>(
            hypha::Topic{"/arena_camera_node/image_raw"}, hypha::bind<&Received::onImage>(this->received)
        );
        this->info = this->bus->subscribe<sensor_msgs::CameraInfo>(
            hypha::Topic{"/arena_camera_node/camera_info"}, hypha::bind<&Received::onInfo>(this->received)
        );
    }

    std::string config(uint64_t image_max_bytes = 400000)
    {
        return writeConfig(
            "process",
            "frame_rate = 20.0\ngrab_timeout_ms = 5000\nimage_max_bytes = " + std::to_string(image_max_bytes)
                + "\n[node]\nname = \"arena_camera_node\"\n"
                  "[ports.outputs.image_raw]\ntopic = \"~/image_raw\"\n"
                  "[ports.outputs.camera_info]\ntopic = \"~/camera_info\"\n"
                + kServerTables
        );
    }

    std::string outputPath() const { return std::string(ARENA_TEST_WORK_DIR) + "/process.log"; }

    void pump(double seconds)
    {
        EXPECT_TRUE(this->bus->runFor(hypha::Duration::fromSeconds(seconds)).ok());
    }

    template <typename Done>
    bool pumpUntil(double seconds, Done done)
    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
        while (!done() && std::chrono::steady_clock::now() < deadline) {
            this->pump(0.02);
        }
        return done();
    }

    Received                                   received;
    std::unique_ptr<hypha::testing::Bus>               bus;
    hypha::testing::Subscriber<sensor_msgs::Image>      image;
    hypha::testing::Subscriber<sensor_msgs::CameraInfo> info;
};

}  // namespace

TEST_F(ProcessTest, ASubscriberReceivesImageAndCameraInfoWithEqualStamps)
{
    setenv("ARENA_FAKE_WIDTH", "320", 1);
    setenv("ARENA_FAKE_HEIGHT", "200", 1);
    setenv("ARENA_FAKE_PIXEL_FORMAT", "RGB8", 1);
    NodeProcess node(ARENA_NODE, this->config(), this->outputPath());
    ASSERT_TRUE(this->pumpUntil(5.0, [this] { return this->received.images.size() >= 10; }));
    node.stop();

    EXPECT_EQ(node.exitCode, 0);
    ASSERT_EQ(this->received.infos.size(), this->received.images.size());
    for (std::size_t index = 0; index < this->received.images.size(); ++index) {
        const sensor_msgs::Image& image = this->received.images[index];
        EXPECT_EQ(image.header.stamp.secs, this->received.infos[index].header.stamp.secs);
        EXPECT_EQ(image.header.stamp.nsecs, this->received.infos[index].header.stamp.nsecs);
        EXPECT_EQ(image.encoding, "rgb8");
        EXPECT_EQ(image.width, 320U);
        EXPECT_EQ(image.height, 200U);
        EXPECT_EQ(image.step, 960U);
        EXPECT_EQ(image.data.size(), 960U * 200U);
        EXPECT_EQ(fake_arena::frameOf(image.data.data()), index + 2) << "no image missing";
    }
    EXPECT_EQ(this->image.missingSequences(), 0U);
}

// The camera sends nothing, so the node is in its first wait for an image, 5 s long.
TEST_F(ProcessTest, InterruptEndsTheNodeWhileTheCameraSendsNothing)
{
    setenv("ARENA_FAKE_STALLED", "1", 1);
    NodeProcess node(ARENA_NODE, this->config(), this->outputPath());
    this->pump(0.6);
    ASSERT_TRUE(node.alive());

    const auto start = std::chrono::steady_clock::now();
    node.interrupt();
    while (node.alive() && std::chrono::steady_clock::now() - start < 10s) {
        std::this_thread::sleep_for(10ms);
    }
    // well under the 5 s wait it interrupts; the shutdown itself took 1.02 s on a busy CI runner
    EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(), 2.5);
    EXPECT_EQ(node.exitCode, 0);
    EXPECT_TRUE(this->received.images.empty());
}

TEST_F(ProcessTest, ACameraThatIsNotThereIsWaitedForAndInterruptEndsTheWait)
{
    setenv("ARENA_FAKE_PLUGGED", "0", 1);
    NodeProcess node(ARENA_NODE, this->config(), this->outputPath());
    this->pump(1.0);
    EXPECT_TRUE(node.alive());
    EXPECT_TRUE(this->received.images.empty());

    const auto start = std::chrono::steady_clock::now();
    node.interrupt();
    while (node.alive() && std::chrono::steady_clock::now() - start < 10s) {
        std::this_thread::sleep_for(10ms);
    }
    EXPECT_LT(std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count(), 1.0);
    EXPECT_EQ(node.exitCode, 0);
}

// The frame of the camera, 640 x 480 mono8, is more than the 1000 bytes the file allows.
TEST_F(ProcessTest, AnImageAboveTheBoundStopsTheNodeAsFailed)
{
    NodeProcess node(ARENA_NODE, this->config(1000), this->outputPath());
    for (int waited = 0; waited < 100 && node.alive(); ++waited) {
        this->pump(0.05);
    }
    EXPECT_FALSE(node.alive());
    EXPECT_EQ(node.exitCode, 70);
    EXPECT_NE(contentsOf(this->outputPath()).find("more than image_max_bytes = 1000"), std::string::npos);
    EXPECT_TRUE(this->received.images.empty());
}
