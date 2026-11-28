// The parameters of the node: the defaults of upstream, each value that a file may give, the rule
// that a given exposure or gain fixes it, the values that the file may not have, and the
// calibration file of camera_info_url and the one that set_camera_info writes.

#include <gtest/gtest.h>

#include <hypha/camera_info.h>
#include <hypha/hypha.h>

#include <filesystem>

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
    EXPECT_DOUBLE_EQ(parameter.exposure_search_timeout.count(), 5.0);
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
    EXPECT_DOUBLE_EQ(parameterOf("exposure_search_timeout = 0.25").exposure_search_timeout.count(), 0.25);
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
             "exposure_search_timeout = 0.0",
             "gamma = \"1\"",
             "camera_frame = 5",
         }) {
        EXPECT_THROW(parameterOf(text), hypha::ParameterError) << text;
    }
}

namespace {

// What camera_calibration writes (ROS 1 and ROS 2): the camera info file that camera_info_url names.
const char* const kCalibration = R"(image_width: 640
image_height: 480
camera_name: front
camera_matrix:
  rows: 3
  cols: 3
  data: [500.0, 0.0, 320.0, 0.0, 501.0, 240.0, 0.0, 0.0, 1.0]
distortion_model: plumb_bob
distortion_coefficients:
  rows: 1
  cols: 5
  data: [0.1, -0.2, 0.001, 0.002, 0.3]
rectification_matrix:
  rows: 3
  cols: 3
  data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
projection_matrix:
  rows: 3
  cols: 4
  data: [500.0, 0.0, 320.0, 0.0, 0.0, 501.0, 240.0, 0.0, 0.0, 0.0, 1.0, 0.0]
)";

// The calibration that a parameter file with camera_info_url = "front.yaml" gives, the file being @p yaml
// beside it (a relative name is read from the directory of the parameter file).
std::optional<arena_camera::Calibration> calibrationOf(const std::string& yaml)
{
    writeFile("front.yaml", yaml);
    const hypha::ConfigContext context(writeConfig("calibration", "camera_info_url = \"front.yaml\"\n"));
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

TEST(Calibration, AFileWithNoCameraInfoUrlHasNone)
{
    const hypha::ConfigContext context(writeConfig("calibration", "frame_rate = 5.0"));
    EXPECT_FALSE(readCalibration());
    EXPECT_TRUE(arena_camera::cameraInfoPath().empty());
}

TEST(Calibration, TheFileIsTheCameraInfoOfRos)
{
    const std::optional<arena_camera::Calibration> calibration = calibrationOf(kCalibration);
    ASSERT_TRUE(calibration);
    const sensor_msgs::CameraInfo& info = calibration->info;
    EXPECT_EQ(calibration->camera_name, "front");
    EXPECT_EQ(info.width, 640U);
    EXPECT_EQ(info.height, 480U);
    EXPECT_EQ(info.distortion_model, "plumb_bob");
    EXPECT_EQ(info.D, (std::vector<double>{0.1, -0.2, 0.001, 0.002, 0.3}));
    EXPECT_EQ(info.K, (std::array<double, 9>{500.0, 0.0, 320.0, 0.0, 501.0, 240.0, 0.0, 0.0, 1.0}));
    EXPECT_EQ(info.R, (std::array<double, 9>{1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0}));
    EXPECT_EQ(info.P, (std::array<double, 12>{500.0, 0.0, 320.0, 0.0, 0.0, 501.0, 240.0, 0.0, 0.0, 0.0, 1.0, 0.0}));
    EXPECT_EQ(info.binning_x, 0U);
    EXPECT_EQ(info.roi.width, 0U);
    EXPECT_TRUE(info.header.frame_id.empty());
}

TEST(Calibration, AMatrixOfTheWrongSizeIsRefused)
{
    const std::string text = kCalibration;
    EXPECT_THROW(calibrationOf(withReplaced(text, "rows: 3\n  cols: 3\n  data: [500.0", "rows: 4\n  cols: 3\n  data: [500.0")),
                 hypha::ConfigError);
    EXPECT_THROW(calibrationOf(withReplaced(text, "[500.0, 0.0, 320.0, 0.0, 501.0", "[500.0, 0.0, 320.0, 501.0")),
                 hypha::ConfigError);
    EXPECT_THROW(calibrationOf(withReplaced(text, "cols: 5", "cols: 8")), hypha::ConfigError);
    EXPECT_THROW(calibrationOf(withReplaced(text, "image_width: 640", "image_width: 0")), hypha::ConfigError);
}

TEST(Calibration, AMissingFieldIsRefused)
{
    const std::string text = kCalibration;
    EXPECT_THROW(calibrationOf(withReplaced(text, "distortion_model: plumb_bob\n", "")), hypha::ConfigError);
    EXPECT_THROW(calibrationOf(withReplaced(text, "image_height: 480\n", "")), hypha::ConfigError);
}

// camera_info_manager goes on uncalibrated when the file is not there yet: set_camera_info creates it.
TEST(Calibration, AFileThatIsNotThereYetIsNoCalibration)
{
    const hypha::ConfigContext context(writeConfig("calibration", "camera_info_url = \"absent.yaml\"\n"));
    EXPECT_FALSE(readCalibration());
    EXPECT_EQ(arena_camera::cameraInfoPath(), std::string(ARENA_TEST_WORK_DIR) + "/absent.yaml");
}

// What set_camera_info writes is what camera_info_url reads back, to the last digit.
TEST(Calibration, WhatIsWrittenIsReadBack)
{
    sensor_msgs::CameraInfo info = calibrationOf(kCalibration)->info;
    info.K[0] = 1234.5678901234567;
    info.D.push_back(1e-9);
    info.binning_x = 2;
    info.binning_y = 3;
    info.roi.x_offset = 4;
    info.roi.height = 5;
    info.roi.width = 6;
    info.roi.do_rectify = true;
    const std::string path = std::string(ARENA_TEST_WORK_DIR) + "/written.yaml";
    ASSERT_EQ(arena_camera::writeCameraInfo(path, info, "rear"), "");

    std::string name;
    const sensor_msgs::CameraInfo read = hypha::readCameraInfo(path, &name);
    EXPECT_EQ(name, "rear");
    EXPECT_EQ(read.width, info.width);
    EXPECT_EQ(read.K, info.K);
    EXPECT_EQ(read.D, info.D);
    EXPECT_EQ(read.P, info.P);
    EXPECT_EQ(read.binning_x, 2U);
    EXPECT_EQ(read.binning_y, 3U);
    EXPECT_EQ(read.roi.x_offset, 4U);
    EXPECT_EQ(read.roi.height, 5U);
    EXPECT_EQ(read.roi.width, 6U);
    EXPECT_TRUE(read.roi.do_rectify);
}

TEST(Calibration, ACameraInfoThatCannotBeReadBackIsNotWritten)
{
    sensor_msgs::CameraInfo info = calibrationOf(kCalibration)->info;
    info.distortion_model = "";
    const std::string path = std::string(ARENA_TEST_WORK_DIR) + "/refused.yaml";
    EXPECT_NE(arena_camera::writeCameraInfo(path, info, "rear"), "");
    EXPECT_FALSE(std::filesystem::exists(path));
}
