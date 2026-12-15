// The services of the node: the seven setters of arena_camera_ros and set_camera_info, as request and
// reply topics (ports/request_reply), called from the bus node of the test and from the shell with
// `hypha topic pub`, against the node as it runs in this process with the test double of the Arena API.
// The setters are answered by the worker that owns the camera. Each case is a process of its own (a
// process reads one parameter file).

#include <gtest/gtest.h>

#include <hypha/camera_info.h>
#include <hypha/hypha.h>
#include <hypha/testing/bus.h>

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
#include <vector>

#include <request_reply/request_reply.h>

#include "arena_camera/arena_camera_node.h"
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
        this->bus = std::make_unique<hypha::testing::Bus>("arena_camera_test", path);
        this->node = std::make_unique<arena_camera::ArenaCameraNode>();
        this->node->setup();
        const auto begun = this->node->start();
        ASSERT_TRUE(begun.has_value()) << begun.error();
        this->node->started();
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

    void onImage(const hypha::testing::MessagePtr<sensor_msgs::Image>&) { ++this->images; }
    void onInfo(const hypha::testing::MessagePtr<sensor_msgs::CameraInfo>& message) { this->lastInfo = *message; }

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

    // Calls @p service from the bus node: the call on its request topic, and the bus pumped until the reply
    // of its id is on the reply topic. A setter may take seconds (the retries of the camera).
    template <typename Srv>
    request_reply::Reply<Srv> call(const std::string& service, const typename Srv::Request& request)
    {
        auto calls = this->bus->template advertise<request_reply::Call<Srv>>(hypha::Topic{service + "/request"});
        std::vector<request_reply::Reply<Srv>> replies;
        auto subscription = this->bus->template subscribe<request_reply::Reply<Srv>>(
            hypha::Topic{service + "/reply"},
            [&replies](const hypha::testing::MessagePtr<request_reply::Reply<Srv>>& reply) { replies.push_back(*reply); });
        EXPECT_TRUE(this->pumpUntil(2.0, [&] { return calls.subscriberCount().value_or(0) > 0; }));
        request_reply::Call<Srv> call;
        call.id = ++this->lastId;
        call.request = request;
        EXPECT_TRUE(calls.publish(call));
        const auto mine = [&] {
            return std::find_if(replies.begin(), replies.end(), [&](const auto& reply) { return reply.id == call.id; });
        };
        EXPECT_TRUE(this->pumpUntil(30.0, [&] { return mine() != replies.end(); }));
        if (mine() == replies.end()) {
            request_reply::Reply<Srv> none;
            none.error = "no reply";
            return none;
        }
        return *mine();
    }

    // What `hypha topic <arguments>` printed and its exit code, the shell calling the node.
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
            const std::string command = std::string(ARENA_HYPHA_TOOL) + " topic " + arguments + " 2>&1";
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

    std::unique_ptr<hypha::testing::Bus>                   bus;
    std::unique_ptr<arena_camera::ArenaCameraNode> node;
    hypha::testing::Subscriber<sensor_msgs::Image>          image;
    hypha::testing::Subscriber<sensor_msgs::CameraInfo>     info;
    std::atomic<uint64_t>                          images{0};
    sensor_msgs::CameraInfo                        lastInfo;
    uint64_t                                       lastId = 0;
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
    ASSERT_TRUE(exposure.ok()) << exposure.error;
    EXPECT_TRUE(exposure.response.success);
    EXPECT_FLOAT_EQ(exposure.response.reached_exposure, 20000.0F);

    const auto gain =
        this->call<camera_control_msgs::SetGain>(std::string(kNode) + "/set_gain", {.target_gain = 0.25F});
    ASSERT_TRUE(gain.ok()) << gain.error;
    EXPECT_TRUE(gain.response.success);
    EXPECT_FLOAT_EQ(gain.response.reached_gain, 12.0F);  // a part of the range [0, 48]

    const auto gamma =
        this->call<camera_control_msgs::SetGamma>(std::string(kNode) + "/set_gamma", {.target_gamma = 2.0F});
    ASSERT_TRUE(gamma.ok()) << gamma.error;
    EXPECT_TRUE(gamma.response.success);
    EXPECT_FLOAT_EQ(gamma.response.reached_gamma, 2.0F);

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
    ASSERT_TRUE(high.ok()) << high.error;
    EXPECT_TRUE(high.response.success);
    EXPECT_FLOAT_EQ(high.response.reached_exposure, 1.0e6F);

    const auto low =
        this->call<camera_control_msgs::SetGamma>(std::string(kNode) + "/set_gamma", {.target_gamma = 0.0F});
    ASSERT_TRUE(low.ok()) << low.error;
    EXPECT_FLOAT_EQ(low.response.reached_gamma, 0.1F);
}

// A camera that streams keeps its binning ("does not support binning, will keep the current
// settings", which upstream answers as a success), and the answer says what it has.
TEST_F(ServicesTest, TheBinningOfAStreamingCameraStaysAndTheAnswerSaysSo)
{
    this->start();
    const auto binning = this->call<camera_control_msgs::SetBinning>(
        std::string(kNode) + "/set_binning", {.target_binning_x = 2, .target_binning_y = 2});
    ASSERT_TRUE(binning.ok()) << binning.error;
    EXPECT_TRUE(binning.response.success);
    EXPECT_EQ(binning.response.reached_binning_x, 1U);
    EXPECT_EQ(binning.response.reached_binning_y, 1U);
}

// upstream's setROI is "TODO: set ROI" and returns true.
TEST_F(ServicesTest, SetRoiIsTheStubOfUpstream)
{
    this->start();
    const auto roi = this->call<camera_control_msgs::SetROI>(
        std::string(kNode) + "/set_roi", {.target_roi = {.x_offset = 1, .y_offset = 2, .height = 30, .width = 40}});
    ASSERT_TRUE(roi.ok()) << roi.error;
    EXPECT_TRUE(roi.response.success);
    EXPECT_EQ(roi.response.reached_roi.width, 0U);
}

TEST_F(ServicesTest, SleepingStopsTheGrabbingAndAwakeningStartsIt)
{
    this->start();
    this->listen();
    ASSERT_TRUE(this->pumpUntil(3.0, [this] { return this->images >= 3; }));

    const auto asleep =
        this->call<camera_control_msgs::SetSleeping>(std::string(kNode) + "/set_sleeping", {.set_sleeping = true});
    ASSERT_TRUE(asleep.ok()) << asleep.error;
    EXPECT_TRUE(asleep.response.success);
    this->pump(0.2);  // a frame that was already on its way
    const uint64_t triggers = Camera::instance().triggers();
    const uint64_t images = this->images;
    this->pump(0.8);
    EXPECT_EQ(Camera::instance().triggers(), triggers) << "no image is grabbed while it sleeps";
    EXPECT_EQ(this->images, images);

    const auto awake =
        this->call<camera_control_msgs::SetSleeping>(std::string(kNode) + "/set_sleeping", {.set_sleeping = false});
    ASSERT_TRUE(awake.ok()) << awake.error;
    EXPECT_TRUE(this->pumpUntil(2.0, [&] { return this->images >= images + 3; }));
}

// The image of the double has the mean 127.5, whatever the exposure (it is a pattern of bytes).
TEST_F(ServicesTest, ABrightnessThatTheImageHasIsReachedAtOnce)
{
    this->start();
    const auto brightness = this->call<camera_control_msgs::SetBrightness>(
        std::string(kNode) + "/set_brightness",
        {.target_brightness = 128, .brightness_continuous = false, .exposure_auto = true, .gain_auto = true});
    ASSERT_TRUE(brightness.ok()) << brightness.error;
    EXPECT_TRUE(brightness.response.success);
    EXPECT_EQ(brightness.response.reached_brightness, 127);
    EXPECT_FLOAT_EQ(brightness.response.reached_exposure_time, 10000.0F);  // what the camera has
}

// With both auto functions off the brightness cannot be reached, upstream says so and answers false; with
// one on, the search ends when the brightness stops changing, and answers false with what it measured.
TEST_F(ServicesTest, ABrightnessThatCannotBeReachedIsFalse)
{
    this->start();
    const auto fixed = this->call<camera_control_msgs::SetBrightness>(
        std::string(kNode) + "/set_brightness",
        {.target_brightness = 10, .brightness_continuous = false, .exposure_auto = false, .gain_auto = false});
    ASSERT_TRUE(fixed.ok()) << fixed.error;
    EXPECT_FALSE(fixed.response.success);
    EXPECT_EQ(fixed.response.reached_brightness, 127);

    const auto searched = this->call<camera_control_msgs::SetBrightness>(
        std::string(kNode) + "/set_brightness",
        {.target_brightness = 10, .brightness_continuous = false, .exposure_auto = true, .gain_auto = false});
    ASSERT_TRUE(searched.ok()) << searched.error;
    EXPECT_FALSE(searched.response.success);
    EXPECT_EQ(searched.response.reached_brightness, 127);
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
    ASSERT_TRUE(stored.ok()) << stored.error;
    EXPECT_TRUE(stored.response.success) << stored.response.status_message;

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
    ASSERT_TRUE(stored.ok()) << stored.error;
    EXPECT_FALSE(stored.response.success);
    EXPECT_NE(stored.response.status_message.find("camera_info_url"), std::string::npos)
        << stored.response.status_message;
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
    EXPECT_FALSE(exposure.ok());
    EXPECT_NE(exposure.error.find("not ready"), std::string::npos) << exposure.error;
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
    EXPECT_FALSE(refused.ok());
    EXPECT_NE(refused.error.find("not ready"), std::string::npos) << refused.error;

    Camera::instance().plug();
    const uint64_t before = this->images;
    ASSERT_TRUE(this->pumpUntil(6.0, [&] { return this->images >= before + 3 && this->node->ready(); }));
    const auto gain = this->call<camera_control_msgs::SetGain>(std::string(kNode) + "/set_gain", {.target_gain = 0.5F});
    ASSERT_TRUE(gain.ok()) << gain.error;
    EXPECT_FLOAT_EQ(gain.response.reached_gain, 24.0F);
}

// The parameter file that the port installs has the tables of every service: a node started with it
// serves them all, each on its request topic.
TEST_F(ServicesTest, TheInstalledParameterFileServesEverySetter)
{
    this->startFrom(ARENA_INSTALLED_CONFIG);
    const auto sleeping =
        this->call<camera_control_msgs::SetSleeping>(std::string(kNode) + "/set_sleeping", {.set_sleeping = false});
    ASSERT_TRUE(sleeping.ok()) << sleeping.error;
    EXPECT_TRUE(sleeping.response.success);
    const ToolRun list = this->tool("list -v");
    EXPECT_EQ(list.code, 0) << list.out;
    for (const char* service : {"set_binning", "set_roi", "set_exposure", "set_gain", "set_gamma", "set_brightness",
                                "set_sleeping", "set_camera_info"}) {
        EXPECT_NE(list.out.find(std::string(kNode) + "/" + service + "/request"), std::string::npos) << service << ": " << list.out;
    }
}

// The shell: `hypha topic pub` takes the type of a request topic from the node's subscription (the
// definition of the call) and sends the call; the reply of its id is on the reply topic.
TEST_F(ServicesTest, TheOperatorCallsTheSettersFromTheShell)
{
    this->start();
    this->listen();
    ASSERT_TRUE(this->pumpUntil(3.0, [this] { return this->images >= 3; }));
    std::vector<request_reply::Reply<camera_control_msgs::SetExposure>> exposures;
    auto replies = this->bus->subscribe<request_reply::Reply<camera_control_msgs::SetExposure>>(
        hypha::Topic{std::string(kNode) + "/set_exposure/reply"},
        [&exposures](const hypha::testing::MessagePtr<request_reply::Reply<camera_control_msgs::SetExposure>>& reply) {
            exposures.push_back(*reply);
        });

    const ToolRun exposure =
        this->tool(std::string("pub ") + kNode + "/set_exposure/request 'id = 7001' 'request.target_exposure = 20000'");
    EXPECT_EQ(exposure.code, 0) << exposure.out;
    ASSERT_TRUE(this->pumpUntil(10.0, [&] { return !exposures.empty(); })) << exposure.out;
    EXPECT_EQ(exposures.front().id, 7001U);
    EXPECT_TRUE(exposures.front().response.success);
    EXPECT_FLOAT_EQ(exposures.front().response.reached_exposure, 20000.0F);
    EXPECT_TRUE(contains(Camera::instance().writes(), "ExposureTime=20000"));

    // A call that does not fit the type is the tool's failure and names the field.
    const ToolRun refused =
        this->tool(std::string("pub ") + kNode + "/set_exposure/request 'id = 7002' 'request.target_exposure = \"fast\"'");
    EXPECT_EQ(refused.code, 1) << refused.out;
    EXPECT_NE(refused.out.find("target_exposure"), std::string::npos) << refused.out;
}

// The shell, while the camera is not there: the call is refused, and the reply of its id says why.
TEST_F(ServicesTest, TheOperatorIsRefusedWhileTheCameraIsNotThere)
{
    Camera::instance().unplug();
    this->start();
    this->pump(0.3);
    std::vector<request_reply::Reply<camera_control_msgs::SetExposure>> exposures;
    auto replies = this->bus->subscribe<request_reply::Reply<camera_control_msgs::SetExposure>>(
        hypha::Topic{std::string(kNode) + "/set_exposure/reply"},
        [&exposures](const hypha::testing::MessagePtr<request_reply::Reply<camera_control_msgs::SetExposure>>& reply) {
            exposures.push_back(*reply);
        });

    const ToolRun exposure =
        this->tool(std::string("pub ") + kNode + "/set_exposure/request 'id = 7101' 'request.target_exposure = 20000'");
    EXPECT_EQ(exposure.code, 0) << exposure.out;
    ASSERT_TRUE(this->pumpUntil(10.0, [&] { return !exposures.empty(); })) << exposure.out;
    EXPECT_EQ(exposures.front().id, 7101U);
    EXPECT_FALSE(exposures.front().ok());
    EXPECT_NE(exposures.front().error.find("not ready"), std::string::npos) << exposures.front().error;
}
