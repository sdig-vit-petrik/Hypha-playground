#pragma once

// The Arena SDK's system, device and image as arena_camera_node.cpp of arena_camera_ros used
// them (the globals pSystem_, pDevice_, pImage_ and the functions on them), as one object.
// Every wait of it, for the camera, for its trigger, for an image and for a setting to be
// taken, ends at once when the stop is requested.

#include <ArenaApi.h>
#include <sensor_msgs/Image.h>

#include <cstddef>
#include <functional>
#include <span>

#include <chrono>
#include <cstddef>
#include <functional>
#include <optional>
#include <stop_token>
#include <string>

#include "arena_camera/camera_parameter.h"

namespace arena_camera {

// What startGrabbing learned from the camera.
struct Stream
{
    // The encoding, size and step of the images; the other fields are the node's.
    sensor_msgs::Image image;
    // The size of the camera's window before binning: the size of the CameraInfo.
    uint32_t           info_width = 0, info_height = 0;
};

class ArenaDevice
{
  public:
    /// @param grab_timeout How long one image is waited for.
    ArenaDevice(std::stop_token stop, std::chrono::milliseconds grab_timeout);
    ~ArenaDevice();

    ArenaDevice(const ArenaDevice&) = delete;
    ArenaDevice& operator=(const ArenaDevice&) = delete;

    /// Opens the camera whose DeviceUserID is @p device_user_id (or ends with it), or the
    /// first one found when it is empty.
    /// @return False when there is none.
    bool open(const std::string& device_user_id);
    bool isConnected();
    /// Destroys the device and closes the system.
    void close();

    /// Writes the settings of @p parameter to the camera, starts its stream and takes a first
    /// image. @p parameter keeps the frame rate that the camera gave.
    /// @return Nothing when the camera refused a setting or sent no image.
    std::optional<Stream> startGrabbing(CameraParameter& parameter);

    /// Triggers the camera and puts the image it sends, and the time it arrived, into @p image.
    /// @return False when there is no image: a timeout, an error of the camera or a stop.
    bool grabImage(sensor_msgs::Image& image);

    /// As grabImage(image), with the pixels copied into @p slot, the loaned field of a
    /// publisher's slot (height * step bytes; any other size is no image), once; @p image
    /// gets the time.
    bool grabImage(sensor_msgs::Image& image, std::span<std::byte> slot);

    // Each sets what it can reach: a target outside of the camera's range is moved to its
    // limit, and the value that was set comes back in @p reached.
    bool setBinningX(const size_t& target_binning_x, size_t& reached_binning_x);
    bool setBinningY(const size_t& target_binning_y, size_t& reached_binning_y);
    bool setExposure(const float& target_exposure, float& reached_exposure);
    bool setGain(const float& target_gain, float& reached_gain);
    bool setGamma(const float& target_gamma, float& reached_gamma);

    /// setBrightness of upstream (the service set_brightness): grabs images of the shape of
    /// @p frame (its encoding, height and step; the pixels are not used) and measures their mean.
    /// @return True when the brightness is within 1 of @p target_brightness; false when neither
    /// auto function is asked for, the brightness stopped changing or @p exposure_search_timeout
    /// is over. @p reached_brightness is the last brightness measured, or 0 with no image.
    bool setBrightness(int target_brightness, int& reached_brightness, bool exposure_auto, bool gain_auto,
                       std::chrono::duration<double> exposure_search_timeout, const sensor_msgs::Image& frame);

    float currentGain();
    float currentExposure();

  private:
    // Grabs one image, hands its pixels to @p store, and stamps @p image.
    bool grabImage(sensor_msgs::Image& image, const std::function<void(const uint8_t*)>& store);

    float       currentGamma();
    int64_t     currentBinningX();
    int64_t     currentBinningY();
    std::string currentROSEncoding();

    bool setImageEncoding(const std::string& ros_encoding);
    bool setBinningXValue(const size_t& target_binning_x, size_t& reached_binning_x);
    bool setBinningYValue(const size_t& target_binning_y, size_t& reached_binning_y);
    bool setExposureValue(const float& target_exposure, float& reached_exposure);
    bool setGainValue(const float& target_gain, float& reached_gain);
    bool setGammaValue(const float& target_gamma, float& reached_gamma);

    void           disableAllRunningAutoBrightessFunctions();
    bool           retry(std::chrono::seconds timeout, const std::function<bool()>& attempt);
    bool           waitUntilTriggerArmed();
    Arena::IImage* getImage();

    std::stop_token           stop_;
    std::chrono::milliseconds grab_timeout_;
    Arena::ISystem*           pSystem_ = nullptr;
    Arena::IDevice*           pDevice_ = nullptr;
    Arena::IImage*            pImage_ = nullptr;
};

}  // namespace arena_camera
