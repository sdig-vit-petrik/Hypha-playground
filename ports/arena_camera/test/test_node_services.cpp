// The services of the node: the seven setters of arena_camera_ros and set_camera_info, called by a
// client of a second node (a blocking client on a thread of the test, the way a tool calls) and
// from the shell with `hypha service call`, against the node as it runs in this process with the
// test double of the Arena API. The setters are answered by the worker that owns the camera. Each
// case is a process of its own (a process reads one parameter file).

#include <gtest/gtest.h>

#include <hypha/camera_info.h>
#include <hypha/hypha.h>

#include <camera_control_msgs/SetBinning.h>
#include <camera_control_msgs/SetBrightness.h>
#include <camera_control_msgs/SetExposure.h>
#include <camera_control_msgs/SetGain.h>
#include <camera_control_msgs/SetGamma.h>
#include <camera_control_msgs/SetROI.h>
#include <camera_control_msgs/SetSleeping.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>
#include <arena_camera_msgs/SetCameraInfo.h>

#include <sys/wait.h>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <filesystem>
#include <optional>
#include <string>
#include <thread>

#include "arena_camera/arena_camera_node.h"
#include "arena_camera/qos.h"
#include "arena_camera/service_policy.h"
#include "config_file.h"
#include "fake_arena.h"
#include "server_tables.h"

namespace {

using fake_arena::Camera;

constexpr const char* kNode = "/arena_camera_node";

bool contains(const std::vector<std::string>& writes, const std::string& write)
{
    return std::find(writes.begin(), writes.end(), write) != writes.end();
}

class ServicesTest : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        fake_arena::Settings settings;
        settings.max_frame_rate = 100.0;
        Camera::instance().reset(settings);
    }

    // The node on a bus node of the test, started as runNode starts it; @p extra are more keys.
    void start(const std::string& extra = "")
    {
        this->startFrom(writeConfig(
            "services",
            "frame_rate = 20.0\nimage_max_bytes = 400000\nexposure_search_timeout = 0.5\n" + extra
                + "\n[node]\nname = \"arena_camera_node\"\n"
                  "[ports.outputs.image_raw]\ntopic = \"~/image_raw\"\n"
                  "[ports.outputs.camera_info]\ntopic = \"~/camera_info\"\n"
                + kServerTables));
    }

    // The same, with the parameter file at @p path.
    void startFrom(const std::string& path)
    {
        this->bus = std::make_unique<hypha::Node>("arena_camera_test", path);
        this->node = std::make_unique<arena_camera::ArenaCameraNode>();
        this->node->setup(*this->bus);
        this->node->started(*this->bus);
        if (Camera::instance().isPlugged()) {
            this->waitReady();
        }
    }

    // Runs the bus until the camera is started: before, a setter is refused.
    void waitReady()
    {
        ASSERT_TRUE(this->pumpUntil(5.0, [this] { return this->node->ready(); }));
    }

    // Subscribes to the images and the camera infos, as a viewer does.
    void listen()
    {
        this->image = this->bus->subscribe<sensor_msgs::Image>(
            hypha::Topic{std::string(kNode) + "/image_raw"}, hypha::bind<&ServicesTest::onImage>(*this));
        this->info = this->bus->subscribe<sensor_msgs::CameraInfo>(
            hypha::Topic{std::string(kNode) + "/camera_info"}, hypha::bind<&ServicesTest::onInfo>(*this));
    }

    void onImage(const hypha::MessagePtr<sensor_msgs::Image>&) { ++this->images; }
    void onInfo(const hypha::MessagePtr<sensor_msgs::CameraInfo>& message) { this->lastInfo = *message; }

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

    // Calls @p service from a thread of the test, the way a tool does, while this thread runs the
    // bus node, which is where the handler of the server runs.
    template <typename Srv>
    hypha::CallResult<Srv> call(const std::string& service, const typename Srv::Request& request)
    {
        std::optional<hypha::CallResult<Srv>> result;
        std::atomic<bool>                     done{false};
        std::thread                           caller([&] {
            auto client = this->bus->template serviceClient<Srv>(hypha::Service{service}, hypha::blocking);
            EXPECT_TRUE(client.waitForServer(hypha::Duration::fromSeconds(2.0)));
            result = client.callAndWait(request);
            done = true;
        });
        const bool answered = this->pumpUntil(30.0, [&] { return done.load(); });
        caller.join();
        EXPECT_TRUE(answered);
        return *result;
    }

    // What `hypha service <arguments>` printed and its exit code, the shell calling the node.
    struct ToolRun
    {
        std::string out;
        int         code = -1;
    };

    ToolRun tool(const std::string& arguments)
    {
        ToolRun           run;
        std::atomic<bool> done{false};
        std::thread       shell([&] {
            const std::string command = std::string(ARENA_HYPHA_TOOL) + " service " + arguments + " 2>&1";
            FILE*             pipe = popen(command.c_str(), "r");
            if (pipe != nullptr) {
                char buffer[256];
                while (std::fgets(buffer, sizeof(buffer), pipe) != nullptr) {
                    run.out += buffer;
                }
                const int status = pclose(pipe);
                run.code = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
            }
            done = true;
        });
        EXPECT_TRUE(this->pumpUntil(30.0, [&] { return done.load(); }));
        shell.join();
        return run;
    }

    std::unique_ptr<hypha::Node>                   bus;
    std::unique_ptr<arena_camera::ArenaCameraNode> node;
    hypha::Subscriber<sensor_msgs::Image>          image;
    hypha::Subscriber<sensor_msgs::CameraInfo>     info;
    std::atomic<uint64_t>                          images{0};
    sensor_msgs::CameraInfo                        lastInfo;
};

}  // namespace

// The setters are answered by the worker between two grabs, and the worker goes on grabbing.
TEST_F(ServicesTest, TheSettersAreAnsweredByTheWorkerWhileItGrabs)
{
    this->start();
    this->listen();
    ASSERT_TRUE(this->pumpUntil(3.0, [this] { return this->images >= 3; }));
    Camera::instance().clearWrites();

    const auto exposure = this->call<camera_control_msgs::SetExposure>(
        std::string(kNode) + "/set_exposure", {.target_exposure = 20000.0F});
    ASSERT_TRUE(exposure.ok()) << exposure.description();
    EXPECT_TRUE(exposure.response().success);
    EXPECT_FLOAT_EQ(exposure.response().reached_exposure, 20000.0F);

    const auto gain =
        this->call<camera_control_msgs::SetGain>(std::string(kNode) + "/set_gain", {.target_gain = 0.25F});
    ASSERT_TRUE(gain.ok()) << gain.description();
    EXPECT_TRUE(gain.response().success);
    EXPECT_FLOAT_EQ(gain.response().reached_gain, 12.0F);  // a part of the range [0, 48]

    const auto gamma =
        this->call<camera_control_msgs::SetGamma>(std::string(kNode) + "/set_gamma", {.target_gamma = 2.0F});
    ASSERT_TRUE(gamma.ok()) << gamma.description();
    EXPECT_TRUE(gamma.response().success);
    EXPECT_FLOAT_EQ(gamma.response().reached_gamma, 2.0F);

    // The camera was written by the worker, in this order.
    const std::vector<std::string> writes = Camera::instance().writes();
    EXPECT_TRUE(contains(writes, "ExposureTime=20000"));
    EXPECT_TRUE(contains(writes, "Gain=12"));
    EXPECT_TRUE(contains(writes, "Gamma=2"));

    const uint64_t before = this->images;
    EXPECT_TRUE(this->pumpUntil(2.0, [&] { return this->images >= before + 3; })) << "the grabbing went on";
}

// Upstream moves a target out of the range of the camera to its limit and answers success.
TEST_F(ServicesTest, ATargetOutOfRangeIsMovedToTheLimit)
{
    this->start();
    const auto high = this->call<camera_control_msgs::SetExposure>(
        std::string(kNode) + "/set_exposure", {.target_exposure = 5.0e6F});
    ASSERT_TRUE(high.ok()) << high.description();
    EXPECT_TRUE(high.response().success);
    EXPECT_FLOAT_EQ(high.response().reached_exposure, 1.0e6F);

    const auto low =
        this->call<camera_control_msgs::SetGamma>(std::string(kNode) + "/set_gamma", {.target_gamma = 0.0F});
    ASSERT_TRUE(low.ok()) << low.description();
    EXPECT_FLOAT_EQ(low.response().reached_gamma, 0.1F);
}

// A camera that streams keeps its binning ("does not support binning, will keep the current
// settings", which upstream answers as a success), and the answer says what it has.
TEST_F(ServicesTest, TheBinningOfAStreamingCameraStaysAndTheAnswerSaysSo)
{
    this->start();
    const auto binning = this->call<camera_control_msgs::SetBinning>(
        std::string(kNode) + "/set_binning", {.target_binning_x = 2, .target_binning_y = 2});
    ASSERT_TRUE(binning.ok()) << binning.description();
    EXPECT_TRUE(binning.response().success);
    EXPECT_EQ(binning.response().reached_binning_x, 1U);
    EXPECT_EQ(binning.response().reached_binning_y, 1U);
}

// upstream's setROI is "TODO: set ROI" and returns true.
TEST_F(ServicesTest, SetRoiIsTheStubOfUpstream)
{
    this->start();
    const auto roi = this->call<camera_control_msgs::SetROI>(
        std::string(kNode) + "/set_roi", {.target_roi = {.x_offset = 1, .y_offset = 2, .height = 30, .width = 40}});
    ASSERT_TRUE(roi.ok()) << roi.description();
    EXPECT_TRUE(roi.response().success);
    EXPECT_EQ(roi.response().reached_roi.width, 0U);
}

TEST_F(ServicesTest, SleepingStopsTheGrabbingAndAwakeningStartsIt)
{
    this->start();
    this->listen();
    ASSERT_TRUE(this->pumpUntil(3.0, [this] { return this->images >= 3; }));

    const auto asleep =
        this->call<camera_control_msgs::SetSleeping>(std::string(kNode) + "/set_sleeping", {.set_sleeping = true});
    ASSERT_TRUE(asleep.ok()) << asleep.description();
    EXPECT_TRUE(asleep.response().success);
    this->pump(0.2);  // a frame that was already on its way
    const uint64_t triggers = Camera::instance().triggers();
    const uint64_t images = this->images;
    this->pump(0.8);
    EXPECT_EQ(Camera::instance().triggers(), triggers) << "no image is grabbed while it sleeps";
    EXPECT_EQ(this->images, images);

    const auto awake =
        this->call<camera_control_msgs::SetSleeping>(std::string(kNode) + "/set_sleeping", {.set_sleeping = false});
    ASSERT_TRUE(awake.ok()) << awake.description();
    EXPECT_TRUE(this->pumpUntil(2.0, [&] { return this->images >= images + 3; }));
}

// The image of the double has the mean 127.5, whatever the exposure (it is a pattern of bytes).
TEST_F(ServicesTest, ABrightnessThatTheImageHasIsReachedAtOnce)
{
    this->start();
    const auto brightness = this->call<camera_control_msgs::SetBrightness>(
        std::string(kNode) + "/set_brightness",
        {.target_brightness = 128, .brightness_continuous = false, .exposure_auto = true, .gain_auto = true});
    ASSERT_TRUE(brightness.ok()) << brightness.description();
    EXPECT_TRUE(brightness.response().success);
    EXPECT_EQ(brightness.response().reached_brightness, 127);
    EXPECT_FLOAT_EQ(brightness.response().reached_exposure_time, 10000.0F);  // what the camera has
}

// With both auto functions off the brightness cannot be reached, upstream says so and answers false; with
// one on, the search ends when the brightness stops changing, and answers false with what it measured.
TEST_F(ServicesTest, ABrightnessThatCannotBeReachedIsFalse)
{
    this->start();
    const auto fixed = this->call<camera_control_msgs::SetBrightness>(
        std::string(kNode) + "/set_brightness",
        {.target_brightness = 10, .brightness_continuous = false, .exposure_auto = false, .gain_auto = false});
    ASSERT_TRUE(fixed.ok()) << fixed.description();
    EXPECT_FALSE(fixed.response().success);
    EXPECT_EQ(fixed.response().reached_brightness, 127);

    const auto searched = this->call<camera_control_msgs::SetBrightness>(
        std::string(kNode) + "/set_brightness",
        {.target_brightness = 10, .brightness_continuous = false, .exposure_auto = true, .gain_auto = false});
    ASSERT_TRUE(searched.ok()) << searched.description();
    EXPECT_FALSE(searched.response().success);
    EXPECT_EQ(searched.response().reached_brightness, 127);
}

namespace {

sensor_msgs::CameraInfo calibrated()
{
    sensor_msgs::CameraInfo info;
    info.width = 640;
    info.height = 480;
    info.distortion_model = "plumb_bob";
    info.D = {0.1, -0.2, 0.001, 0.002, 0.3};
    info.K = {500.0, 0.0, 320.0, 0.0, 501.0, 240.0, 0.0, 0.0, 1.0};
    info.R = {1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0};
    info.P = {500.0, 0.0, 320.0, 0.0, 0.0, 501.0, 240.0, 0.0, 0.0, 0.0, 1.0, 0.0};
    return info;
}

}  // namespace

// set_camera_info: the camera info that was sent is the one that is published from then on, and it
// is stored where camera_info_url says, so that the next start reads it.
TEST_F(ServicesTest, TheCameraInfoThatIsSetIsPublishedAndStored)
{
    const std::string path = std::string(ARENA_TEST_WORK_DIR) + "/stored_camera.yaml";
    std::filesystem::remove(path);
    this->start("camera_frame = \"front\"\ncamera_info_url = \"stored_camera.yaml\"\n");
    // The file is not there yet: the camera runs uncalibrated, and set_camera_info creates it.
    this->listen();
    ASSERT_TRUE(this->pumpUntil(3.0, [this] { return this->images >= 2; }));
    EXPECT_DOUBLE_EQ(this->lastInfo.K[0], 0.0);

    const auto stored =
        this->call<arena_camera_msgs::SetCameraInfo>(std::string(kNode) + "/set_camera_info", {.camera_info = calibrated()});
    ASSERT_TRUE(stored.ok()) << stored.description();
    EXPECT_TRUE(stored.response().success) << stored.response().status_message;

    const uint64_t before = this->images;
    ASSERT_TRUE(this->pumpUntil(2.0, [&] { return this->images >= before + 3 && this->lastInfo.K[0] == 500.0; }));
    EXPECT_EQ(this->lastInfo.header.frame_id, "front");
    EXPECT_EQ(this->lastInfo.distortion_model, "plumb_bob");
    EXPECT_DOUBLE_EQ(this->lastInfo.D[4], 0.3);

    ASSERT_TRUE(std::filesystem::exists(path));
    const sensor_msgs::CameraInfo stored_info = hypha::readCameraInfo(path);
    EXPECT_EQ(stored_info.K, calibrated().K);
    EXPECT_EQ(stored_info.D, calibrated().D);
    EXPECT_EQ(stored_info.width, 640U);
}

// camera_info_manager that cannot store says so, and takes the camera info all the same.
TEST_F(ServicesTest, WithoutACameraInfoUrlTheCameraInfoIsTakenAndNotStored)
{
    this->start();
    this->listen();
    ASSERT_TRUE(this->pumpUntil(3.0, [this] { return this->images >= 2; }));
    const auto stored =
        this->call<arena_camera_msgs::SetCameraInfo>(std::string(kNode) + "/set_camera_info", {.camera_info = calibrated()});
    ASSERT_TRUE(stored.ok()) << stored.description();
    EXPECT_FALSE(stored.response().success);
    EXPECT_NE(stored.response().status_message.find("camera_info_url"), std::string::npos)
        << stored.response().status_message;
    EXPECT_TRUE(this->pumpUntil(2.0, [this] { return this->lastInfo.K[0] == 500.0; }));
}

// A camera that is not there yet cannot be set: the call is refused, and says why, at once.
TEST_F(ServicesTest, ACameraThatIsNotThereRefusesTheSetters)
{
    Camera::instance().unplug();
    this->start();
    this->pump(0.3);
    const auto exposure = this->call<camera_control_msgs::SetExposure>(
        std::string(kNode) + "/set_exposure", {.target_exposure = 20000.0F});
    EXPECT_EQ(exposure.outcome(), hypha::CallOutcome::Refused) << exposure.description();
    EXPECT_NE(exposure.description().find("not ready"), std::string::npos) << exposure.description();
    EXPECT_FALSE(contains(Camera::instance().writes(), "ExposureTime=20000"));
}

TEST_F(ServicesTest, ARemovedCameraRefusesTheSettersAndAnswersThemAgainWhenItComesBack)
{
    this->start();
    this->listen();
    ASSERT_TRUE(this->pumpUntil(3.0, [this] { return this->images >= 3; }));
    Camera::instance().unplug();
    ASSERT_TRUE(this->pumpUntil(2.0, [this] { return !this->node->ready(); }));
    const auto refused = this->call<camera_control_msgs::SetGain>(std::string(kNode) + "/set_gain", {.target_gain = 0.5F});
    EXPECT_EQ(refused.outcome(), hypha::CallOutcome::Refused) << refused.description();

    Camera::instance().plug();
    const uint64_t before = this->images;
    ASSERT_TRUE(this->pumpUntil(6.0, [&] { return this->images >= before + 3 && this->node->ready(); }));
    const auto gain = this->call<camera_control_msgs::SetGain>(std::string(kNode) + "/set_gain", {.target_gain = 0.5F});
    ASSERT_TRUE(gain.ok()) << gain.description();
    EXPECT_FLOAT_EQ(gain.response().reached_gain, 24.0F);
}

// The parameter file that the port installs has the tables of every service: a node started with it
// serves them all.
TEST_F(ServicesTest, TheInstalledParameterFileServesEverySetter)
{
    this->startFrom(ARENA_INSTALLED_CONFIG);
    const auto sleeping =
        this->call<camera_control_msgs::SetSleeping>(std::string(kNode) + "/set_sleeping", {.set_sleeping = false});
    ASSERT_TRUE(sleeping.ok()) << sleeping.description();
    EXPECT_TRUE(sleeping.response().success);
    for (const char* service : {"set_binning", "set_roi", "set_exposure", "set_gain", "set_gamma", "set_brightness",
                                "set_sleeping", "set_camera_info"}) {
        const ToolRun info = this->tool(std::string("info ") + kNode + "/" + service);
        EXPECT_EQ(info.code, 0) << service << ": " << info.out;
    }
}

// The shell: `hypha service call` encodes a request of a type it was never built with, because the
// server registered the definitions of its .srv, and prints the response.
TEST_F(ServicesTest, TheOperatorCallsTheSettersFromTheShell)
{
    this->start();
    this->listen();
    ASSERT_TRUE(this->pumpUntil(3.0, [this] { return this->images >= 3; }));

    const ToolRun exposure = this->tool(std::string("call ") + kNode + "/set_exposure 'target_exposure = 20000'");
    EXPECT_EQ(exposure.code, 0) << exposure.out;
    EXPECT_NE(exposure.out.find("reached_exposure = 20000"), std::string::npos) << exposure.out;
    EXPECT_NE(exposure.out.find("success = true"), std::string::npos) << exposure.out;
    EXPECT_TRUE(contains(Camera::instance().writes(), "ExposureTime=20000"));

    const ToolRun gain = this->tool(std::string("call ") + kNode + "/set_gain 'target_gain = 0.5'");
    EXPECT_EQ(gain.code, 0) << gain.out;
    EXPECT_NE(gain.out.find("reached_gain = 24"), std::string::npos) << gain.out;

    const ToolRun asleep = this->tool(std::string("call ") + kNode + "/set_sleeping 'set_sleeping = true'");
    EXPECT_EQ(asleep.code, 0) << asleep.out;
    EXPECT_NE(asleep.out.find("success = true"), std::string::npos) << asleep.out;

    // A request that does not fit the type is the tool's failure and names the field.
    const ToolRun refused = this->tool(std::string("call ") + kNode + "/set_exposure 'target_exposure = \"fast\"'");
    EXPECT_EQ(refused.code, 1) << refused.out;
    EXPECT_NE(refused.out.find("target_exposure"), std::string::npos) << refused.out;
}

TEST_F(ServicesTest, TheOperatorIsRefusedWhileTheCameraIsNotThere)
{
    Camera::instance().unplug();
    this->start();
    this->pump(0.3);
    const ToolRun exposure = this->tool(std::string("call ") + kNode + "/set_exposure 'target_exposure = 20000'");
    EXPECT_EQ(exposure.code, 2) << exposure.out;  // refused
    EXPECT_NE(exposure.out.find("not ready"), std::string::npos) << exposure.out;
}
