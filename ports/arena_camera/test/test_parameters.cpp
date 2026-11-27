// The parameters of the node: the defaults of upstream, each value that a file may give, the rule
// that a given exposure or gain fixes it, the values that the file may not have, and the
// calibration table.

#include <gtest/gtest.h>

#include <hypha/hypha.h>

#include <sensor_msgs/image_encodings.h>

#include "arena_camera/camera_info.h"
#include "arena_camera/camera_parameter.h"
#include "config_file.h"

namespace {

using arena_camera::CameraParameter;
using arena_camera::readCameraParameter;
using arena_camera::readCalibration;

CameraParameter parameterOf(const std::string& text)
{
    const hypha::ConfigContext context(writeConfig("parameters", text));
    return readCameraParameter();
}

}  // namespace

TEST(CameraParameter, AFileWithNoKeysGivesTheDefaultsOfUpstream)
{
    const CameraParameter parameter = parameterOf("");
    EXPECT_EQ(parameter.camera_frame, "arena_camera");
    EXPECT_EQ(parameter.device_user_id, "");
    EXPECT_DOUBLE_EQ(parameter.frame_rate, 5.0);
    EXPECT_EQ(parameter.image_encoding, "");
    EXPECT_FALSE(parameter.binning_x);
    EXPECT_FALSE(parameter.binning_y);
    EXPECT_FALSE(parameter.exposure);
    EXPECT_FALSE(parameter.gain);
    EXPECT_FALSE(parameter.gamma);
    EXPECT_TRUE(parameter.exposure_auto);
    EXPECT_TRUE(parameter.gain_auto);
    EXPECT_EQ(parameter.grab_timeout, std::chrono::milliseconds(5000));
}

TEST(CameraParameter, EveryKeyIsRead)
{
    const CameraParameter parameter = parameterOf(R"(
        camera_frame = "front"
        device_user_id = "cam_front"
        frame_rate = 12.5
        image_encoding = "rgb8"
        binning_x = 2
        binning_y = 3
        exposure = 20000.0
        gain = 0.25
        gamma = 0.8
        grab_timeout_ms = 750
    )");
    EXPECT_EQ(parameter.camera_frame, "front");
    EXPECT_EQ(parameter.device_user_id, "cam_front");
    EXPECT_DOUBLE_EQ(parameter.frame_rate, 12.5);
    EXPECT_EQ(parameter.image_encoding, "rgb8");
    EXPECT_EQ(parameter.binning_x, 2U);
    EXPECT_EQ(parameter.binning_y, 3U);
    EXPECT_DOUBLE_EQ(*parameter.exposure, 20000.0);
    EXPECT_DOUBLE_EQ(*parameter.gain, 0.25);
    EXPECT_DOUBLE_EQ(*parameter.gamma, 0.8);
    EXPECT_EQ(parameter.grab_timeout, std::chrono::milliseconds(750));
}

// The table of eight cases in readFromRosParameterServer: a value that is given fixes it, and its
// auto mode is off whatever the file says; without the value the auto mode is the file's, true by default.
TEST(CameraParameter, AGivenExposureOrGainTurnsItsAutoModeOff)
{
    struct Case
    {
        std::string value;
        std::string automatic;
        bool        expected_auto;
    };
    const std::vector<Case> cases = {
        {"", "", true},   {"", "exposure_auto = true", true},   {"", "exposure_auto = false", false},
        {"exposure = 5000.0", "", false}, {"exposure = 5000.0", "exposure_auto = true", false},
        {"exposure = 5000.0", "exposure_auto = false", false},
    };
    for (const Case& test : cases) {
        const CameraParameter parameter = parameterOf(test.value + "\n" + test.automatic + "\n");
        EXPECT_EQ(parameter.exposure_auto, test.expected_auto) << test.value << " / " << test.automatic;
        EXPECT_TRUE(parameter.gain_auto);
    }
    for (const Case& test : cases) {
        const std::string value = test.value.empty() ? "" : "gain = 0.5";
        std::string       automatic = test.automatic;
        if (!automatic.empty()) {
            automatic.replace(0, std::string("exposure").size(), "gain");
        }
        const CameraParameter parameter = parameterOf(value + "\n" + automatic + "\n");
        EXPECT_EQ(parameter.gain_auto, test.expected_auto) << value << " / " << automatic;
        EXPECT_TRUE(parameter.exposure_auto);
    }
}

TEST(CameraParameter, TheLimitsOfEachRangeAreAccepted)
{
    EXPECT_DOUBLE_EQ(parameterOf("frame_rate = -1").frame_rate, -1.0);
    EXPECT_DOUBLE_EQ(*parameterOf("exposure = 10000000.0").exposure, 1e7);
    EXPECT_DOUBLE_EQ(*parameterOf("gain = 0.0").gain, 0.0);
    EXPECT_DOUBLE_EQ(*parameterOf("gain = 1.0").gain, 1.0);
    EXPECT_EQ(parameterOf("binning_x = 0").binning_x, 0U);
    EXPECT_EQ(parameterOf("binning_y = 32").binning_y, 32U);
    EXPECT_EQ(parameterOf("grab_timeout_ms = 1").grab_timeout, std::chrono::milliseconds(1));
}

// Upstream reset these to the default and went on; the node refuses them (guide section 2.3).
TEST(CameraParameter, AValueOutOfItsRangeIsRefused)
{
    for (const std::string& text : {
             "frame_rate = 0.0",
             "frame_rate = -2.0",
             "frame_rate = \"5\"",
             "exposure = 0.0",
             "exposure = -1.0",
             "exposure = 10000001.0",
             "gain = 1.5",
             "gain = -0.5",
             "binning_x = 33",
             "binning_x = -1",
             "binning_y = 33",
             "image_encoding = \"rgba8\"",
             "image_encoding = \"nonsense\"",
             "grab_timeout_ms = 0",
             "grab_timeout_ms = 600001",
             "gamma = \"1\"",
             "camera_frame = 5",
         }) {
        EXPECT_THROW(parameterOf(text), hypha::ParameterError) << text;
    }
}

namespace {

const char* const kCalibration = R"(
    [calibration]
    camera_name = "front"
    image_width = 640
    image_height = 480
    distortion_model = "plumb_bob"
    [calibration.camera_matrix]
    rows = 3
    cols = 3
    data = [500.0, 0.0, 320.0, 0.0, 501.0, 240.0, 0.0, 0.0, 1.0]
    [calibration.distortion_coefficients]
    rows = 1
    cols = 5
    data = [0.1, -0.2, 0.001, 0.002, 0.3]
    [calibration.rectification_matrix]
    rows = 3
    cols = 3
    data = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
    [calibration.projection_matrix]
    rows = 3
    cols = 4
    data = [500.0, 0.0, 320.0, 0.0, 0.0, 501.0, 240.0, 0.0, 0.0, 0.0, 1.0, 0.0]
)";

std::optional<sensor_msgs::CameraInfo> calibrationOf(const std::string& text)
{
    const hypha::ConfigContext context(writeConfig("calibration", text));
    return readCalibration();
}

std::string withReplaced(std::string text, const std::string& from, const std::string& to)
{
    const std::size_t at = text.find(from);
    EXPECT_NE(at, std::string::npos) << from;
    text.replace(at, from.size(), to);
    return text;
}

}  // namespace

TEST(Calibration, AFileWithNoCalibrationTableHasNone)
{
    EXPECT_FALSE(calibrationOf("frame_rate = 5.0"));
}

TEST(Calibration, TheTableIsTheCameraInfoFileOfRos)
{
    const std::optional<sensor_msgs::CameraInfo> info = calibrationOf(kCalibration);
    ASSERT_TRUE(info);
    EXPECT_EQ(info->width, 640U);
    EXPECT_EQ(info->height, 480U);
    EXPECT_EQ(info->distortion_model, "plumb_bob");
    EXPECT_EQ(info->D, (std::vector<double>{0.1, -0.2, 0.001, 0.002, 0.3}));
    EXPECT_EQ(info->K, (std::array<double, 9>{500.0, 0.0, 320.0, 0.0, 501.0, 240.0, 0.0, 0.0, 1.0}));
    EXPECT_EQ(info->R, (std::array<double, 9>{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0}));
    EXPECT_EQ(info->P, (std::array<double, 12>{500.0, 0.0, 320.0, 0.0, 0.0, 501.0, 240.0, 0.0, 0.0, 0.0, 1.0, 0.0}));
    EXPECT_EQ(info->binning_x, 0U);
    EXPECT_EQ(info->roi.width, 0U);
    EXPECT_TRUE(info->header.frame_id.empty());
}

TEST(Calibration, AMatrixOfTheWrongSizeIsRefused)
{
    const std::string text = kCalibration;
    EXPECT_THROW(calibrationOf(withReplaced(text, "rows = 3\n    cols = 3\n    data = [500.0", "rows = 4\n    cols = 3\n    data = [500.0")),
                 hypha::ParameterError);
    EXPECT_THROW(calibrationOf(withReplaced(text, "[500.0, 0.0, 320.0, 0.0, 501.0", "[500.0, 0.0, 320.0, 501.0")),
                 hypha::ParameterError);
    EXPECT_THROW(calibrationOf(withReplaced(text, "cols = 5", "cols = 8")), hypha::ParameterError);
    EXPECT_THROW(calibrationOf(withReplaced(text, "image_width = 640", "image_width = 0")), hypha::ParameterError);
}

TEST(Calibration, AMissingFieldIsRefused)
{
    const std::string text = kCalibration;
    EXPECT_THROW(calibrationOf(withReplaced(text, "    distortion_model = \"plumb_bob\"\n", "")), hypha::ParameterError);
    EXPECT_THROW(calibrationOf(withReplaced(text, "    image_height = 480\n", "")), hypha::ParameterError);
}
