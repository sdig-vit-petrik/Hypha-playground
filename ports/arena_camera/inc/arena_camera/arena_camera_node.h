#pragma once

// The node of arena_camera_ros: init() and spin() of ArenaCameraNode and the loop of main.cpp,
// on one worker thread that owns the camera and the two publishers. The services of the node
// (the seven setters of upstream and set_camera_info) are answered by that worker, between two
// grabs: the handler of a service only hands its request over (Request::defer, Hypha cpp-api.md
// section 8.1).

#include <hypha/hypha.h>

#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>
#include <arena_camera_msgs/SetCameraInfo.h>

#include <atomic>
#include <condition_variable>
#include <deque>
#include <memory>
#include <mutex>
#include <optional>
#include <stop_token>
#include <string_view>
#include <thread>

#include "arena_camera/arena_device.h"
#include "arena_camera/camera_info.h"
#include "arena_camera/camera_parameter.h"

namespace arena_camera {

// A request of a service, held for the worker (arena_camera_node.cpp).
class Command;

class ArenaCameraNode final : public hypha::ApplicationNode
{
  public:
    // The bus is not joined yet: read and check the parameters.
    ArenaCameraNode();

    // The worker ends as soon as it is asked to (every wait of it does), and closes the camera.
    ~ArenaCameraNode() override;

    void setup(hypha::Node& node) override;
    void started(hypha::Node& node) override;

    /// True while the camera is started and the services answer; false while it is waited for, was
    /// removed or the node ends.
    bool ready() const { return this->ready_.load(); }

  private:
    // main.cpp: init, then spin at the frame rate until the stop.
    void run(std::stop_token stop);
    void loop(std::stop_token stop);

    // init(): waits for the camera, writes its settings and starts it.
    bool init(ArenaDevice& device, std::stop_token stop);
    bool waitForCamera(ArenaDevice& device, std::stop_token stop);

    // The services: each handler hands its request to the worker, which answers it from the thread
    // that owns the camera. A camera that is not started or was removed refuses the request.
    template <typename Srv, typename Work>
    hypha::ServiceServer serve(hypha::Node& node, const char* port, Work work);
    void push(std::unique_ptr<Command> command);
    // Answers the requests that wait, on the worker.
    void answerCommands(ArenaDevice& device);
    // Refuses the requests that wait, for a camera that is gone.
    void refuseCommands(std::string_view reason);
    // Waits for the next frame and answers the requests that come while it waits.
    // @return False when the stop was requested.
    bool idle(ArenaDevice& device, std::stop_token stop, std::chrono::nanoseconds duration);
    void applyCameraInfo(const sensor_msgs::CameraInfo& info, arena_camera_msgs::SetCameraInfo::Response& response);

    // One turn of the loop: reconnects a camera that was removed, grabs and publishes an image
    // when someone listens.
    // @return False when the worker has to end: a camera that does not come back.
    bool spin(ArenaDevice& device, std::stop_token stop);

    bool nobodyListens() const;
    // Grabs an image into the image publisher's slot and publishes it with its CameraInfo.
    // @return False when the camera gave no image.
    bool grabAndPublish(ArenaDevice& device);
    void publishInfo(const hypha_msgs::RosTime& stamp);

    CameraParameter            parameter_;
    std::optional<Calibration> calibration_;
    std::string                camera_info_path_;
    uint64_t                   image_max_bytes_;

    hypha::Publisher<sensor_msgs::Image>      image_raw_;
    hypha::Publisher<sensor_msgs::CameraInfo> camera_info_;

    // What the worker publishes: the image's fields without its pixels, and its CameraInfo,
    // kept between frames.
    sensor_msgs::Image      image_;
    sensor_msgs::CameraInfo info_;

    // The requests that wait for the worker, and the state of the camera for the handlers.
    std::mutex                            commands_mutex_;
    std::condition_variable_any           commands_wake_;
    std::deque<std::unique_ptr<Command>>  commands_;
    std::atomic<bool>                     ready_{false};
    // set_sleeping: no image is grabbed while it is set. Owned by the worker.
    bool                                  sleeping_ = false;

    hypha::ServiceServer set_binning_;
    hypha::ServiceServer set_roi_;
    hypha::ServiceServer set_exposure_;
    hypha::ServiceServer set_gain_;
    hypha::ServiceServer set_gamma_;
    hypha::ServiceServer set_brightness_;
    hypha::ServiceServer set_sleeping_;
    hypha::ServiceServer set_camera_info_;

    // Declared last: it ends first.
    std::jthread worker_;
};

}  // namespace arena_camera
