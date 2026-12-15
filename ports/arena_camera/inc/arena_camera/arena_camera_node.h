#pragma once

// The node of arena_camera_ros: init() and spin() of ArenaCameraNode and the loop of main.cpp,
// on one worker thread that owns the camera. The worker grabs an image and rings the bell of the
// node, whose step copies the image into the slot of the image output and sends it with its
// CameraInfo: only the step calls hypha. The services of the node (the seven setters of upstream and
// set_camera_info) are request and reply topics (ports/request_reply), served by a cycle of their
// own at 20 Hz: a step of it hands each call to the worker, which runs it between two grabs, and
// sends the replies of the calls the worker ran.

#include <hypha/hypha.h>

#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/Image.h>
#include <arena_camera_msgs/SetCameraInfo.h>

#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <stop_token>
#include <string_view>
#include <thread>
#include <vector>

#include <camera_control_msgs/SetBinning.h>
#include <camera_control_msgs/SetBrightness.h>
#include <camera_control_msgs/SetExposure.h>
#include <camera_control_msgs/SetGain.h>
#include <camera_control_msgs/SetGamma.h>
#include <camera_control_msgs/SetROI.h>
#include <camera_control_msgs/SetSleeping.h>
#include <request_reply/request_reply.h>

#include "arena_camera/arena_device.h"
#include "arena_camera/camera_info.h"
#include "arena_camera/camera_parameter.h"

namespace arena_camera {

// A request of a service, held for the worker (arena_camera_node.cpp).
class Command;

class ArenaCameraNode final : public hypha::Node
{
  public:
    // The bus is not joined yet: read and check the parameters.
    ArenaCameraNode();

    // The worker ends as soon as it is asked to (every wait of it does), and closes the camera.
    ~ArenaCameraNode() override;

    void setup() override;
    void started() override;
    // Sends the image the worker grabbed with its CameraInfo, and tells the worker whether anyone
    // listens.
    void step(const hypha::CycleTime& time) override;

    /// True while the camera is started and the services answer; false while it is waited for, was
    /// removed or the node ends.
    bool ready() const { return this->ready_.load(); }

    /// From the worker: the reply to a call, which the next step of the services sends.
    void answer(std::function<void()> send);

  private:
    // main.cpp: init, then spin at the frame rate until the stop.
    void run(std::stop_token stop);
    void loop(std::stop_token stop);

    // init(): waits for the camera, writes its settings and starts it.
    bool init(ArenaDevice& device, std::stop_token stop);
    bool waitForCamera(ArenaDevice& device, std::stop_token stop);

    // The services: a step of the cycle hands each call to the worker, which runs it on the thread
    // that owns the camera. A camera that is not started or was removed refuses the call.
    template <typename Srv, typename Work>
    void serve(request_reply::Server<Srv>& server, Work work);
    void push(std::unique_ptr<Command> command);
    // The step of the cycle of the services.
    struct Serve
    {
        ArenaCameraNode* node;
        void operator()(const hypha::CycleTime&) const;
    };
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
    // Grabs an image into the worker's buffer and hands it to the step.
    // @return False when the camera gave no image.
    bool grabAndHandOver(ArenaDevice& device);
    // Sets what the step sends with the next image: the image's fields without its pixels, and its CameraInfo.
    void publishSettings();

    CameraParameter            parameter_;
    std::optional<Calibration> calibration_;
    std::string                camera_info_path_;
    uint64_t                   image_max_bytes_;

    Output<sensor_msgs::Image>      image_raw_;
    Output<sensor_msgs::CameraInfo> camera_info_;
    hypha::Bell                     bell_;

    // What the worker grabs into and what it sets the camera by: the image's fields and its pixels,
    // and its CameraInfo, kept between frames. The worker's alone.
    sensor_msgs::Image      image_;
    sensor_msgs::CameraInfo info_;

    // The hand-over from the worker to the step, under frame_mutex_: what the step sends with the
    // next image, and the newest image the step has not sent (an older one is dropped).
    struct Frame
    {
        hypha_msgs::RosTime  stamp;
        std::vector<uint8_t> pixels;
    };
    std::mutex              frame_mutex_;
    sensor_msgs::Image      sent_head_;  // the image's fields, no pixels
    sensor_msgs::CameraInfo sent_info_;
    std::optional<Frame>    frame_;
    uint64_t                frames_dropped_ = 0;
    // Set by the step, read by the worker: some subscriber may want an image.
    std::atomic<bool>       wanted_{false};

    // The requests that wait for the worker, and the state of the camera for the handlers.
    std::mutex                            commands_mutex_;
    std::condition_variable_any           commands_wake_;
    std::deque<std::unique_ptr<Command>>  commands_;
    std::atomic<bool>                     ready_{false};
    // The replies the worker made, which the next step sends.
    std::vector<std::function<void()>>    answers_;
    // set_sleeping: no image is grabbed while it is set. Owned by the worker.
    bool                                  sleeping_ = false;

    // The cycle of the services, declared before its ports, which release it first; and what each step
    // does with the calls of each server.
    request_reply::ServiceCycle                          services_{"services"};
    request_reply::Server<camera_control_msgs::SetBinning>    set_binning_{services_, "set_binning"};
    request_reply::Server<camera_control_msgs::SetROI>        set_roi_{services_, "set_roi"};
    request_reply::Server<camera_control_msgs::SetExposure>   set_exposure_{services_, "set_exposure"};
    request_reply::Server<camera_control_msgs::SetGain>       set_gain_{services_, "set_gain"};
    request_reply::Server<camera_control_msgs::SetGamma>      set_gamma_{services_, "set_gamma"};
    request_reply::Server<camera_control_msgs::SetBrightness> set_brightness_{services_, "set_brightness"};
    request_reply::Server<camera_control_msgs::SetSleeping>   set_sleeping_{services_, "set_sleeping"};
    request_reply::Server<arena_camera_msgs::SetCameraInfo>   set_camera_info_{services_, "set_camera_info"};
    std::vector<std::function<void()>>                   take_calls_;

    // Declared last: it ends first.
    std::jthread worker_;
};

}  // namespace arena_camera
