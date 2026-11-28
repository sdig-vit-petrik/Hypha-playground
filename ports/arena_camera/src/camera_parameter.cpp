// ArenaCameraParameter::readFromRosParameterServer and validateParameterSet of
// arena_camera_ros, for a parameter file. Where the ROS node reset a value that is out of its
// range to the default and went on, the node refuses the file (guide section 2.3).

#include "arena_camera/camera_parameter.h"

#include <hypha/hypha.h>

#include "arena_camera/encoding_conversions.h"

HYPHA_LOG_MODULE_INIT("arena_camera")

namespace arena_camera {

namespace {

[[noreturn]] void refuse(const std::string& key, const std::string& reason)
{
    throw hypha::ParameterError("hypha: parameter '" + key + "': " + reason);
}

double readFrameRate(const hypha::ConfigView& settings)
{
    const double frame_rate = settings.optional<double>("frame_rate", 5.0, hypha::constraints::finite());
    if (frame_rate != -1.0 && frame_rate <= 0.0) {
        refuse("frame_rate", "expected -1 (the fastest the camera does) or a positive rate");
    }
    return frame_rate;
}

std::string readImageEncoding(const hypha::ConfigView& settings)
{
    const std::string encoding = settings.optional<std::string>("image_encoding", "");
    std::string gen_api_encoding;
    if (!encoding.empty() && !encoding_conversions::ros2GenAPI(encoding, gen_api_encoding)) {
        refuse("image_encoding", "'" + encoding + "' has no GenICam pixel format here");
    }
    return encoding;
}

std::optional<size_t> readBinning(const hypha::ConfigView& settings, const std::string& key)
{
    const std::optional<int64_t> binning = settings.optional<int64_t>(key, hypha::constraints::range(0, 32));
    return binning ? std::optional<size_t>(static_cast<size_t>(*binning)) : std::nullopt;
}

std::optional<double> readExposure(const hypha::ConfigView& settings)
{
    const std::optional<double> exposure = settings.optional<double>("exposure", hypha::constraints::finite());
    if (exposure && (*exposure <= 0.0 || *exposure > 1e7)) {
        refuse("exposure", "expected microseconds in (0, 1e7]");
    }
    return exposure;
}

// A value that is given fixes it, and its auto mode is off whatever "<name>_auto" says: that is
// the table of eight cases of readFromRosParameterServer, which comes to this one rule.
bool readAuto(const hypha::ConfigView& settings, const std::string& name, bool value_given)
{
    const std::optional<bool> automatic = settings.optional<bool>(name + "_auto");
    if (value_given && automatic == true) {
        HYPHA_LOG_WARN("{}_auto is ignored because {} is given.", name, name);
    }
    return !value_given && automatic.value_or(true);
}

}  // namespace

CameraParameter readCameraParameter()
{
    const hypha::ConfigView settings = hypha::config();
    CameraParameter parameter;
    parameter.camera_frame = settings.optional<std::string>("camera_frame", "arena_camera");
    parameter.device_user_id = settings.optional<std::string>("device_user_id", "");
    parameter.frame_rate = readFrameRate(settings);
    parameter.image_encoding = readImageEncoding(settings);
    parameter.binning_x = readBinning(settings, "binning_x");
    parameter.binning_y = readBinning(settings, "binning_y");
    parameter.exposure = readExposure(settings);
    parameter.gain = settings.optional<double>("gain", hypha::constraints::range(0.0, 1.0));
    parameter.gamma = settings.optional<double>("gamma", hypha::constraints::finite());
    parameter.exposure_auto = readAuto(settings, "exposure", parameter.exposure.has_value());
    parameter.gain_auto = readAuto(settings, "gain", parameter.gain.has_value());
    parameter.grab_timeout =
        std::chrono::milliseconds(settings.optional<int64_t>("grab_timeout_ms", 5000, hypha::constraints::range(1, 600000)));
    parameter.exposure_search_timeout = std::chrono::duration<double>(
        settings.optional<double>("exposure_search_timeout", 5.0, hypha::constraints::range(0.01, 600.0)));

    if (!parameter.device_user_id.empty()) {
        HYPHA_LOG_INFO("Trying to open the following camera: {}", parameter.device_user_id);
    }
    else
    {
        HYPHA_LOG_INFO("No Device User ID set -> Will open the camera device found first");
    }
    return parameter;
}

}  // namespace arena_camera
