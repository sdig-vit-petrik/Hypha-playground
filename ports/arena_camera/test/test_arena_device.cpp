// The camera of the node against the test double of the Arena API (test/fake_arena): what it
// writes to the camera and in which order, the ranges that its setters keep to, the images it
// takes, and what it does when the camera does not answer or is gone. Upstream has no tests.

#include <gtest/gtest.h>

#include <hypha/hypha.h>

#include <chrono>
#include <future>
#include <thread>

#include "arena_camera/arena_device.h"
#include "fake_arena.h"

namespace {

using namespace std::chrono_literals;
using fake_arena::Camera;
using fake_arena::Settings;

// The parameters of a file with no keys: upstream's defaults.
arena_camera::CameraParameter defaults()
{
    return {"arena_camera", "", 5.0, "", {}, {}, {}, {}, {}, true, true, 1000ms, 5s};
}

double secondsSince(std::chrono::steady_clock::time_point start)
{
    return std::chrono::duration<double>(std::chrono::steady_clock::now() - start).count();
}

class ArenaDeviceTest : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        Settings settings;
        settings.max_frame_rate = 60.0;
        this->camera().reset(settings);
    }

    Camera& camera() { return Camera::instance(); }

    // A device that has opened the camera and not started it.
    arena_camera::ArenaDevice& opened(std::chrono::milliseconds grab_timeout = 1000ms)
    {
        this->device = std::make_unique<arena_camera::ArenaDevice>(this->stop.get_token(), grab_timeout);
        EXPECT_TRUE(this->device->open(""));
        this->camera().clearWrites();
        return *this->device;
    }

    std::stop_source                            stop;
    std::unique_ptr<arena_camera::ArenaDevice> device;
};

}  // namespace

TEST_F(ArenaDeviceTest, ItOpensTheCameraFoundFirstWhenNoIdIsGiven)
{
    arena_camera::ArenaDevice device(this->stop.get_token(), 1000ms);
    EXPECT_TRUE(device.open(""));
    EXPECT_EQ(this->camera().openDevices(), 1U);
    EXPECT_TRUE(device.isConnected());
}

TEST_F(ArenaDeviceTest, ItOpensTheCameraWhoseIdIsTheOneGivenOrEndsWithIt)
{
    for (const std::string& id : {"fake_camera", "camera", "_camera"}) {
        arena_camera::ArenaDevice device(this->stop.get_token(), 1000ms);
        EXPECT_TRUE(device.open(id)) << id;
        EXPECT_EQ(this->camera().openDevices(), 1U) << id;
    }
    EXPECT_EQ(this->camera().openDevices(), 0U);
}

TEST_F(ArenaDeviceTest, ACameraWithAnotherIdIsNotOpenedAndNothingStaysOpen)
{
    for (const std::string& id : {"fake", "other_camera", "fake_camera_2"}) {
        arena_camera::ArenaDevice device(this->stop.get_token(), 1000ms);
        EXPECT_FALSE(device.open(id)) << id;
        EXPECT_EQ(this->camera().openDevices(), 0U) << id;
        EXPECT_EQ(this->camera().openSystems(), 0U) << id;
    }
}

TEST_F(ArenaDeviceTest, NoCameraGivesNothingAndLeavesNothingOpen)
{
    this->camera().unplug();
    arena_camera::ArenaDevice device(this->stop.get_token(), 1000ms);
    EXPECT_FALSE(device.open(""));
    EXPECT_EQ(this->camera().openSystems(), 0U);
}

TEST_F(ArenaDeviceTest, ItWritesTheSettingsInTheOrderOfUpstream)
{
    arena_camera::CameraParameter parameter = defaults();
    parameter.image_encoding = "rgb8";
    parameter.frame_rate = 10.0;
    parameter.exposure = 20000.0;
    parameter.exposure_auto = false;
    parameter.gain = 0.5;
    parameter.gain_auto = false;
    parameter.gamma = 0.5;
    parameter.binning_x = 2;
    parameter.binning_y = 2;

    ASSERT_TRUE(this->opened().startGrabbing(parameter));

    const std::vector<std::string> expected = {
        "PixelFormat=RGB8",
        "TriggerMode=On",
        "TriggerSource=Software",
        "AcquisitionFrameRateEnable=true",
        "AcquisitionFrameRate=10",
        "ExposureAuto=Off",  // from the parameter,
        "ExposureAuto=Off",  // and again from setExposure
        "ExposureTime=20000",
        "GainAuto=Off",
        "GainAuto=Off",
        "Gain=24",
        "GammaEnable=true",
        "Gamma=0.5",
        "BinningHorizontal=2",
        "BinningVertical=2",
        "stream.StreamBufferHandlingMode=NewestOnly",
        "StartStream",
        "TriggerSoftware",
    };
    EXPECT_EQ(this->camera().writes(), expected);
}

TEST_F(ArenaDeviceTest, WithNoSettingGivenItOnlyTriggersAndLeavesTheAutoModesOn)
{
    arena_camera::CameraParameter parameter = defaults();
    ASSERT_TRUE(this->opened().startGrabbing(parameter));

    const std::vector<std::string> expected = {
        "TriggerMode=On",
        "TriggerSource=Software",
        "AcquisitionFrameRateEnable=true",
        "AcquisitionFrameRate=5",
        "ExposureAuto=Continuous",
        "GainAuto=Continuous",
        "stream.StreamBufferHandlingMode=NewestOnly",
        "StartStream",
        "TriggerSoftware",
    };
    EXPECT_EQ(this->camera().writes(), expected);
}

TEST_F(ArenaDeviceTest, ARateAboveWhatTheCameraDoesIsLimitedAndWrittenNowhere)
{
    for (const double requested : {-1.0, 60.0, 100.0}) {
        arena_camera::CameraParameter parameter = defaults();
        parameter.frame_rate = requested;
        arena_camera::ArenaDevice device(this->stop.get_token(), 1000ms);
        ASSERT_TRUE(device.open(""));
        this->camera().clearWrites();
        ASSERT_TRUE(device.startGrabbing(parameter)) << requested;
        EXPECT_DOUBLE_EQ(parameter.frame_rate, 60.0) << requested;
        for (const std::string& write : this->camera().writes()) {
            EXPECT_EQ(write.find("AcquisitionFrameRate"), std::string::npos) << requested << ": " << write;
        }
        device.close();
    }
}

TEST_F(ArenaDeviceTest, TheStreamHasTheEncodingAndTheSizeOfTheFirstImage)
{
    arena_camera::CameraParameter parameter = defaults();
    const std::optional<arena_camera::Stream> stream = this->opened().startGrabbing(parameter);
    ASSERT_TRUE(stream);
    EXPECT_EQ(stream->image.encoding, "mono8");
    EXPECT_EQ(stream->image.width, 640U);
    EXPECT_EQ(stream->image.height, 480U);
    EXPECT_EQ(stream->image.step, 640U);
    EXPECT_EQ(stream->info_width, 640U);
    EXPECT_EQ(stream->info_height, 480U);
}

TEST_F(ArenaDeviceTest, ThePixelFormatOfTheCameraGivesTheEncodingAndTheStep)
{
    const std::vector<std::tuple<std::string, std::string, uint32_t>> formats = {
        {"Mono16", "16UC1", 1280}, {"RGB8", "rgb8", 1920}, {"BGR8", "bgr8", 1920}, {"BayerRG8", "bayer_rggb8", 640},
        {"BayerRG16", "bayer_rggb16", 1280}, {"Coord3D_ABC16", "16UC3", 3840},
    };
    for (const auto& [pixel_format, encoding, step] : formats) {
        Settings settings;
        settings.pixel_format = pixel_format;
        this->camera().reset(settings);
        arena_camera::CameraParameter parameter = defaults();
        const std::optional<arena_camera::Stream> stream = this->opened().startGrabbing(parameter);
        ASSERT_TRUE(stream) << pixel_format;
        EXPECT_EQ(stream->image.encoding, encoding) << pixel_format;
        EXPECT_EQ(stream->image.step, step) << pixel_format;
        this->device.reset();
    }
}

TEST_F(ArenaDeviceTest, ARequestedEncodingChangesThePixelFormat)
{
    arena_camera::CameraParameter parameter = defaults();
    parameter.image_encoding = "bgr8";
    const std::optional<arena_camera::Stream> stream = this->opened().startGrabbing(parameter);
    ASSERT_TRUE(stream);
    EXPECT_EQ(stream->image.encoding, "bgr8");
    EXPECT_EQ(stream->image.step, 1920U);
}

TEST_F(ArenaDeviceTest, APixelFormatWithNoRosEncodingStopsTheStart)
{
    Settings settings;
    settings.pixel_format = "Mono12";
    this->camera().reset(settings);
    arena_camera::CameraParameter parameter = defaults();
    EXPECT_THROW(this->opened().startGrabbing(parameter), std::runtime_error);
}

TEST_F(ArenaDeviceTest, BinningShrinksTheImageAndNotTheSizeOfTheCameraInfo)
{
    arena_camera::CameraParameter parameter = defaults();
    parameter.binning_x = 2;
    parameter.binning_y = 4;
    const std::optional<arena_camera::Stream> stream = this->opened().startGrabbing(parameter);
    ASSERT_TRUE(stream);
    EXPECT_EQ(stream->image.width, 320U);
    EXPECT_EQ(stream->image.height, 120U);
    EXPECT_EQ(stream->image.step, 320U);
    EXPECT_EQ(stream->info_width, 640U);
    EXPECT_EQ(stream->info_height, 480U);
}

TEST_F(ArenaDeviceTest, ACameraThatWasGivenAWindowKeepsIt)
{
    // Upstream never sets a region of interest (setROI is an empty stub): the window of the camera
    // is whatever the camera has.
    Arena::SetNodeValue<int64_t>(&this->camera().nodeMap(), "Width", 400);
    Arena::SetNodeValue<int64_t>(&this->camera().nodeMap(), "Height", 300);
    arena_camera::CameraParameter parameter = defaults();
    const std::optional<arena_camera::Stream> stream = this->opened().startGrabbing(parameter);
    ASSERT_TRUE(stream);
    EXPECT_EQ(stream->image.width, 400U);
    EXPECT_EQ(stream->image.height, 300U);
    EXPECT_EQ(stream->info_width, 400U);
}

TEST_F(ArenaDeviceTest, AnExposureOutsideTheRangeOfTheCameraIsMovedToItsLimit)
{
    arena_camera::ArenaDevice& device = this->opened();
    float                      reached = 0.0F;
    EXPECT_TRUE(device.setExposure(5.0F, reached));
    EXPECT_FLOAT_EQ(reached, 28.0F);
    EXPECT_TRUE(device.setExposure(5.0e6F, reached));
    EXPECT_FLOAT_EQ(reached, 1.0e6F);
    EXPECT_TRUE(device.setExposure(15000.0F, reached));
    EXPECT_FLOAT_EQ(reached, 15000.0F);
    EXPECT_EQ(this->camera().writes().front(), "ExposureAuto=Off");
}

TEST_F(ArenaDeviceTest, TheGainIsAPartOfTheRangeOfTheCamera)
{
    arena_camera::ArenaDevice& device = this->opened();
    float                      reached = 0.0F;
    EXPECT_TRUE(device.setGain(0.0F, reached));
    EXPECT_FLOAT_EQ(reached, 0.0F);
    EXPECT_TRUE(device.setGain(1.0F, reached));
    EXPECT_FLOAT_EQ(reached, 48.0F);
    EXPECT_TRUE(device.setGain(0.25F, reached));
    EXPECT_FLOAT_EQ(reached, 12.0F);
}

// Upstream clamps the percent to the range of the camera in dB, [0, 48], and then scales it: 5 is
// 'in range' and becomes 240 dB, which the camera refuses. The setter tries again until its timeout;
// here the stop ends it.
TEST_F(ArenaDeviceTest, AGainThatTheCameraRefusesGivesUpWhenStopped)
{
    arena_camera::ArenaDevice& device = this->opened();
    this->stop.request_stop();
    float reached = 0.0F;
    EXPECT_FALSE(device.setGain(5.0F, reached));
}

TEST_F(ArenaDeviceTest, GammaIsEnabledFirstAndMovedIntoTheRange)
{
    arena_camera::ArenaDevice& device = this->opened();
    float                      reached = 0.0F;
    EXPECT_TRUE(device.setGamma(2.0F, reached));
    EXPECT_FLOAT_EQ(reached, 2.0F);
    EXPECT_EQ(this->camera().writes().front(), "GammaEnable=true");
    EXPECT_TRUE(device.setGamma(10.0F, reached));
    EXPECT_FLOAT_EQ(reached, 4.0F);
    EXPECT_TRUE(device.setGamma(0.0F, reached));
    EXPECT_FLOAT_EQ(reached, 0.1F);
}

TEST_F(ArenaDeviceTest, ACameraWithoutGammaReportsMinusOne)
{
    this->camera().hide("Gamma");
    this->camera().hide("GammaEnable");
    float reached = 0.0F;
    EXPECT_TRUE(this->opened().setGamma(2.0F, reached));
    EXPECT_FLOAT_EQ(reached, -1.0F);
}

TEST_F(ArenaDeviceTest, BinningOutsideTheRangeOfTheCameraIsMovedToItsLimit)
{
    arena_camera::ArenaDevice& device = this->opened();
    size_t                     reached = 0;
    EXPECT_TRUE(device.setBinningX(0, reached));
    EXPECT_EQ(reached, 1U);
    EXPECT_TRUE(device.setBinningX(9, reached));
    EXPECT_EQ(reached, 4U);
    EXPECT_TRUE(device.setBinningY(2, reached));
    EXPECT_EQ(reached, 2U);
    EXPECT_TRUE(device.setBinningY(32, reached));
    EXPECT_EQ(reached, 4U);
}

TEST_F(ArenaDeviceTest, ACameraThatIsStreamingKeepsItsBinning)
{
    arena_camera::CameraParameter parameter = defaults();
    arena_camera::ArenaDevice&    device = this->opened();
    ASSERT_TRUE(device.startGrabbing(parameter));
    size_t reached = 0;
    EXPECT_TRUE(device.setBinningX(2, reached));  // "does not support binning", as upstream says
    EXPECT_EQ(reached, 1U);
}

TEST_F(ArenaDeviceTest, ItGrabsTheImagesOfTheCameraWithTheTimeTheyCame)
{
    arena_camera::CameraParameter             parameter = defaults();
    arena_camera::ArenaDevice&                device = this->opened();
    const std::optional<arena_camera::Stream> stream = device.startGrabbing(parameter);
    ASSERT_TRUE(stream);
    sensor_msgs::Image image = stream->image;
    ASSERT_EQ(this->camera().imagesHeld(), 0U);

    uint64_t previous = 1;  // the first image went to startGrabbing
    for (int count = 0; count < 3; ++count) {
        const hypha::Time before = hypha::now();
        ASSERT_TRUE(device.grabImage(image));
        const hypha::Time after = hypha::now();

        ASSERT_EQ(image.data.size(), 640U * 480U);
        const uint64_t frame = fake_arena::frameOf(image.data.data());
        EXPECT_EQ(frame, previous + 1);
        previous = frame;
        for (const size_t index : {0UL, 7UL, 8UL, 1000UL, image.data.size() - 9, image.data.size() - 1}) {
            EXPECT_EQ(image.data[index], fake_arena::expectedByte(frame, index, image.data.size())) << index;
        }
        const std::optional<hypha::Time> stamp = hypha::fromRosTime(image.header.stamp);
        ASSERT_TRUE(stamp);
        EXPECT_GE(stamp->nanos(), before.nanos());
        EXPECT_LE(stamp->nanos(), after.nanos());
        EXPECT_EQ(this->camera().imagesHeld(), 0U);
    }
    EXPECT_EQ(this->camera().triggers(), 4U);
}

TEST_F(ArenaDeviceTest, ACameraWithNoTriggerIsGrabbedWithoutOne)
{
    this->camera().hide("TriggerMode");
    arena_camera::CameraParameter             parameter = defaults();
    arena_camera::ArenaDevice&                device = this->opened();
    const std::optional<arena_camera::Stream> stream = device.startGrabbing(parameter);
    ASSERT_TRUE(stream);
    sensor_msgs::Image image = stream->image;
    EXPECT_TRUE(device.grabImage(image));
    EXPECT_EQ(this->camera().triggers(), 0U);
    for (const std::string& write : this->camera().writes()) {
        EXPECT_EQ(write.find("Trigger"), std::string::npos) << write;
    }
}

TEST_F(ArenaDeviceTest, ACameraThatSendsNoImageGivesNoneAfterTheTimeout)
{
    arena_camera::CameraParameter             parameter = defaults();
    arena_camera::ArenaDevice&                device = this->opened(300ms);
    const std::optional<arena_camera::Stream> stream = device.startGrabbing(parameter);
    ASSERT_TRUE(stream);
    sensor_msgs::Image image = stream->image;

    this->camera().stall(true);
    const auto start = std::chrono::steady_clock::now();
    EXPECT_FALSE(device.grabImage(image));
    EXPECT_GE(secondsSince(start), 0.3);
    EXPECT_LT(secondsSince(start), 0.3 + 0.25);

    this->camera().stall(false);  // the frame of that trigger arrives, and the camera works on
    EXPECT_TRUE(device.grabImage(image));
}

TEST_F(ArenaDeviceTest, AStopEndsTheWaitForAnImage)
{
    arena_camera::CameraParameter             parameter = defaults();
    arena_camera::ArenaDevice&                device = this->opened(5000ms);
    const std::optional<arena_camera::Stream> stream = device.startGrabbing(parameter);
    ASSERT_TRUE(stream);
    sensor_msgs::Image image = stream->image;

    this->camera().stall(true);
    std::jthread stopper([this] {
        std::this_thread::sleep_for(100ms);
        this->stop.request_stop();
    });
    const auto start = std::chrono::steady_clock::now();
    EXPECT_FALSE(device.grabImage(image));
    EXPECT_LT(secondsSince(start), 0.1 + 0.3);  // not the 5 s of the timeout
}

TEST_F(ArenaDeviceTest, AStopEndsTheWaitForTheTriggerToBeArmed)
{
    arena_camera::CameraParameter             parameter = defaults();
    arena_camera::ArenaDevice&                device = this->opened(100ms);
    const std::optional<arena_camera::Stream> stream = device.startGrabbing(parameter);
    ASSERT_TRUE(stream);
    sensor_msgs::Image image = stream->image;

    this->camera().disarm(true);
    std::jthread stopper([this] {
        std::this_thread::sleep_for(100ms);
        this->stop.request_stop();
    });
    const auto start = std::chrono::steady_clock::now();
    EXPECT_FALSE(device.grabImage(image));
    EXPECT_LT(secondsSince(start), 0.1 + 0.3);
}

TEST_F(ArenaDeviceTest, ARemovedCameraIsNotConnectedAndGivesNoImage)
{
    arena_camera::CameraParameter             parameter = defaults();
    arena_camera::ArenaDevice&                device = this->opened(5000ms);
    const std::optional<arena_camera::Stream> stream = device.startGrabbing(parameter);
    ASSERT_TRUE(stream);
    sensor_msgs::Image image = stream->image;

    this->camera().unplug();
    EXPECT_FALSE(device.isConnected());
    const auto start = std::chrono::steady_clock::now();
    EXPECT_FALSE(device.grabImage(image));
    EXPECT_LT(secondsSince(start), 1.0);

    device.close();
    EXPECT_EQ(this->camera().openDevices(), 0U);
    EXPECT_EQ(this->camera().openSystems(), 0U);

    this->camera().plug();
    EXPECT_TRUE(device.open(""));
    EXPECT_TRUE(device.startGrabbing(parameter));
}
