#pragma once

// The camera behind the test double of the Arena API (ArenaApi.h and its neighbours): one
// simulated camera for the process, with the features that the driver reads and writes, and
// frames that follow them. A test fixture. It is never installed, and nothing in it is the
// behaviour of a real LUCID camera: where the real one may differ, the report says so.
//
// The camera
//  - keeps its features in a node map with ranges and access modes (the image format is locked
//    while the stream runs but the trigger is not, gamma is writable after GammaEnable,
//    ExposureTime after ExposureAuto is Off, as in the SFNC);
//  - makes a frame when TriggerSoftware is executed (TriggerMode On, source Software) after
//    ExposureTime, and is not armed again for the frame period of its fastest rate; a frame
//    that nobody has fetched is replaced by the next (NewestOnly); with the trigger off it
//    makes frames at AcquisitionFrameRate;
//  - writes the frame counter into the first and the last 8 bytes of every image, little
//    endian, and byte (index * 31) % 256 into the rest: expectedByte().
//
// The process-wide camera starts as the environment says (ARENA_FAKE_WIDTH, _HEIGHT,
// _PIXEL_FORMAT, _USER_ID, _MAX_FRAME_RATE, _PLUGGED=0, _STALLED=1), so the node as a process can be given
// the camera of a test or a measurement.

#include <ArenaApi.h>
#include <GenApi/GenApi.h>

#include <atomic>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <set>
#include <string>
#include <vector>

namespace fake_arena {

class Image;
class NodeMap;
struct Features;

struct Settings
{
    std::string device_user_id = "fake_camera";
    int64_t     sensor_width = 640;
    int64_t     sensor_height = 480;
    std::string pixel_format = "Mono8";
    double      max_frame_rate = 120.0;
    bool        plugged = true;
    bool        stalled = false;

    static Settings fromEnvironment();
};

/// What the camera writes at @p index of the @p size bytes of the image with @p frame.
uint8_t expectedByte(uint64_t frame, size_t index, size_t size);

/// The frame counter an image carries, or what its first 8 bytes read as.
uint64_t frameOf(const uint8_t* data);

class Camera
{
  public:
    static Camera& instance();

    ~Camera();

    /// Power the camera up anew: features at their defaults, counters zero, unplugged or not.
    void reset(const Settings& settings = Settings::fromEnvironment());

    /// The cable is pulled: no device is listed, IsConnected() is false, GetImage() throws.
    void unplug();
    void plug();
    /// The camera takes triggers and sends no frame.
    void stall(bool stalled);
    /// TriggerArmed reads false: the camera is not ready for a trigger.
    void disarm(bool disarmed);
    /// The camera has no such feature (GetNode returns null for it).
    void hide(const std::string& feature);

    /// The device's node map, as a device that is open sees it.
    GenApi::INodeMap& nodeMap();

    /// Every write since reset() or the last clearWrites(), in order: "Gamma=1.5" for a node
    /// of the device, "stream.StreamBufferHandlingMode=NewestOnly" for the stream's,
    /// "TriggerSoftware" for a command, "StartStream".
    std::vector<std::string> writes() const;
    void                     clearWrites();

    uint64_t triggers() const { return triggers_; }
    uint64_t frames() const { return frames_; }
    /// Images handed out by GetImage() and not yet returned by RequeueBuffer().
    size_t imagesHeld() const { return imagesHeld_; }
    size_t openDevices() const { return openDevices_; }
    size_t openSystems() const { return openSystems_; }
    bool   isPlugged() const { return plugged_; }
    bool   isStreaming() const { return streaming_; }

  private:
    friend class System;
    friend class Device;

    Camera();

    void note(const std::string& write);
    void changed(const std::string& feature);
    void startStream(size_t buffers);
    void stopStream();
    void trigger();
    bool armed() const;
    Arena::IImage* acquire(uint64_t timeoutMs);
    void           release(Arena::IBuffer* image);

    std::unique_ptr<Features> features_;
    std::unique_ptr<NodeMap>  device_;
    std::unique_ptr<NodeMap>  stream_;
    std::set<std::string>     hidden_;
    std::vector<std::unique_ptr<Image>> buffers_;

    mutable std::mutex       writesMutex_;
    std::vector<std::string> writes_;

    std::atomic<bool>     plugged_{true};
    std::atomic<bool>     stalled_{false};
    std::atomic<bool>     disarmed_{false};
    std::atomic<bool>     streaming_{false};
    std::atomic<uint64_t> triggers_{0};
    std::atomic<uint64_t> frames_{0};
    std::atomic<size_t>   imagesHeld_{0};
    std::atomic<size_t>   openDevices_{0};
    std::atomic<size_t>   openSystems_{0};

    using Clock = std::chrono::steady_clock;
    Clock::time_point frameDue_;     // when the frame of a trigger, or the next free-running one, is ready
    Clock::time_point armedAgain_;
    bool              framePending_ = false;
    Settings          settings_;
};

}  // namespace fake_arena
