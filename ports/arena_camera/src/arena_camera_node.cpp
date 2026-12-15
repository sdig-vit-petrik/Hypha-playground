/******************************************************************************
 * Software License Agreement (BSD License)
 *
 * Copyright (C) 2016, Magazino GmbH. All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *   * Redistributions of source code must retain the above copyright notice,
 *     this list of conditions and the following disclaimer.
 *   * Redistributions in binary form must reproduce the above copyright
 *     notice, this list of conditions and the following disclaimer in the
 *     documentation and/or other materials provided with the distribution.
 *   * Neither the names of Magazino GmbH nor the names of its
 *     contributors may be used to endorse or promote products derived from
 *     this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 *****************************************************************************/

// ArenaCameraNode::init, initAndRegister and spin, and main.cpp, of arena_camera_ros v1.5 as one
// node with a bell. The camera belongs to the worker thread, the outputs to the step.

#include "arena_camera/arena_camera_node.h"
#include <hypha_log/hypha_log.h>

#include <chrono>
#include <cstring>

#include <hypha/worker.h>

#include "arena_camera/camera_info.h"

HYPHA_LOG_MODULE_INIT("arena_camera")

namespace arena_camera {

// One call of a service, which the worker answers: run() on the camera, or refuse() when the camera is
// gone. Each answers its call once; the next step of the cycle sends the reply.
class Command
{
  public:
    virtual ~Command() = default;
    virtual void run(ArenaDevice& device) = 0;
    virtual void refuse(std::string_view reason) = 0;
};

namespace {

using namespace std::chrono_literals;

template <typename Srv, typename Work>
class SetterCommand final : public Command
{
  public:
    SetterCommand(ArenaCameraNode& node, request_reply::Server<Srv>& server, uint64_t id, typename Srv::Request message, Work work)
        : node_(&node), server_(&server), id_(id), message_(std::move(message)), work_(std::move(work))
    {
    }

    void run(ArenaDevice& device) override
    {
        typename Srv::Response response;
        this->work_(device, this->message_, response);
        this->node_->answer([server = this->server_, id = this->id_, response] { server->reply(id, response); });
    }

    void refuse(std::string_view reason) override
    {
        this->node_->answer([server = this->server_, id = this->id_, why = std::string(reason)] { server->refuse(id, why); });
    }

  private:
    ArenaCameraNode*            node_;
    request_reply::Server<Srv>* server_;
    uint64_t                    id_;
    typename Srv::Request       message_;
    Work                        work_;
};

// What an Image takes besides its pixels: the header, the encoding and the sizes.
constexpr uint64_t kImageOverheadBytes = 4096;

}  // namespace

ArenaCameraNode::ArenaCameraNode()
    : parameter_(readCameraParameter())
    , calibration_(readCalibration())
    , camera_info_path_(cameraInfoPath())
    , image_max_bytes_(hypha::config().required<uint64_t>("image_max_bytes", hypha::constraints::range(1, 1'000'000'000)))
    , image_raw_(*this, "image_raw", hypha::maxPayloadDynamic(image_max_bytes_ + kImageOverheadBytes))
    , camera_info_(*this, "camera_info")
{
}

ArenaCameraNode::~ArenaCameraNode()
{
    this->worker_.request_stop();
    if (this->worker_.joinable()) {
        this->worker_.join();
    }
}

template <typename Srv, typename Work>
void ArenaCameraNode::serve(request_reply::Server<Srv>& server, Work work)
{
    this->take_calls_.push_back([this, &server, work] {
        for (auto& request : server.requests()) {
            if (!this->ready_.load()) {
                request.refuse("the camera is not ready");
                continue;
            }
            this->push(std::make_unique<SetterCommand<Srv, Work>>(*this, server, request.id(), *request, work));
        }
    });
}

void ArenaCameraNode::answer(std::function<void()> send)
{
    const std::lock_guard lock(this->commands_mutex_);
    this->answers_.push_back(std::move(send));
}

void ArenaCameraNode::Serve::operator()(const hypha::CycleTime&) const
{
    for (const auto& take : this->node->take_calls_) {
        take();
    }
    std::vector<std::function<void()>> answers;
    {
        const std::lock_guard lock(this->node->commands_mutex_);
        answers.swap(this->node->answers_);
    }
    for (const auto& send : answers) {
        send();
    }
}

void ArenaCameraNode::push(std::unique_ptr<Command> command)
{
    {
        const std::lock_guard lock(this->commands_mutex_);
        this->commands_.push_back(std::move(command));
    }
    this->commands_wake_.notify_one();
}

void ArenaCameraNode::answerCommands(ArenaDevice& device)
{
    for (;;) {
        std::unique_ptr<Command> command;
        {
            const std::lock_guard lock(this->commands_mutex_);
            if (this->commands_.empty()) {
                return;
            }
            command = std::move(this->commands_.front());
            this->commands_.pop_front();
        }
        command->run(device);
    }
}

void ArenaCameraNode::refuseCommands(std::string_view reason)
{
    std::deque<std::unique_ptr<Command>> waiting;
    {
        const std::lock_guard lock(this->commands_mutex_);
        waiting.swap(this->commands_);
    }
    for (const std::unique_ptr<Command>& command : waiting) {
        command->refuse(reason);
    }
}

bool ArenaCameraNode::idle(ArenaDevice& device, std::stop_token stop, std::chrono::nanoseconds duration)
{
    const auto deadline = std::chrono::steady_clock::now() + duration;
    for (;;) {
        this->answerCommands(device);
        std::unique_lock lock(this->commands_mutex_);
        if (!this->commands_wake_.wait_until(lock, stop, deadline, [this] { return !this->commands_.empty(); })) {
            return !stop.stop_requested();
        }
    }
}

void ArenaCameraNode::setup()
{
    // The worker rings the bell for each image. Without one, a fallback step every 100 ms tells the
    // worker whether anyone listens.
    this->bell_ = this->addBell(hypha::Duration::fromMillis(100));

    // The services of upstream, each answered by what the callback of upstream did.
    this->serve(
        this->set_binning_,
        [](ArenaDevice& device, const camera_control_msgs::SetBinning::Request& request,
           camera_control_msgs::SetBinning::Response& response) {
            size_t reached_binning_x = 0;
            size_t reached_binning_y = 0;
            const bool success_x = device.setBinningX(request.target_binning_x, reached_binning_x);
            const bool success_y = device.setBinningY(request.target_binning_y, reached_binning_y);
            response.reached_binning_x = static_cast<uint32_t>(reached_binning_x);
            response.reached_binning_y = static_cast<uint32_t>(reached_binning_y);
            response.success = success_x && success_y;
        });
    // upstream's setROI is "TODO: set ROI" and returns true, and reached_roi stays empty.
    this->serve(
        this->set_roi_,
        [](ArenaDevice&, const camera_control_msgs::SetROI::Request&, camera_control_msgs::SetROI::Response& response) {
            response.success = true;
        });
    this->serve(
        this->set_exposure_,
        [](ArenaDevice& device, const camera_control_msgs::SetExposure::Request& request,
           camera_control_msgs::SetExposure::Response& response) {
            response.success = device.setExposure(request.target_exposure, response.reached_exposure);
        });
    this->serve(
        this->set_gain_,
        [](ArenaDevice& device, const camera_control_msgs::SetGain::Request& request,
           camera_control_msgs::SetGain::Response& response) {
            response.success = device.setGain(request.target_gain, response.reached_gain);
        });
    this->serve(
        this->set_gamma_,
        [](ArenaDevice& device, const camera_control_msgs::SetGamma::Request& request,
           camera_control_msgs::SetGamma::Response& response) {
            response.success = device.setGamma(request.target_gamma, response.reached_gamma);
        });
    this->serve(
        this->set_brightness_,
        [this](ArenaDevice& device, const camera_control_msgs::SetBrightness::Request& request,
               camera_control_msgs::SetBrightness::Response& response) {
            int reached_brightness = 0;
            response.success = device.setBrightness(
                request.target_brightness, reached_brightness, request.exposure_auto, request.gain_auto,
                this->parameter_.exposure_search_timeout, this->image_);
            response.reached_brightness = reached_brightness;
            // upstream's brightness_continuous branches are comments: nothing is enabled.
            response.reached_exposure_time = device.currentExposure();
            response.reached_gain_value = device.currentGain();
        });
    this->serve(
        this->set_sleeping_,
        [this](ArenaDevice&, const camera_control_msgs::SetSleeping::Request& request,
               camera_control_msgs::SetSleeping::Response& response) {
            this->sleeping_ = request.set_sleeping;
            if (this->sleeping_) {
                HYPHA_LOG_INFO("Setting Arena Camera Node to sleep...");
            } else {
                HYPHA_LOG_INFO("Arena Camera Node continues grabbing");
            }
            response.success = true;
        });
    // The service of camera_info_manager, which stores the calibration of the camera.
    this->serve(
        this->set_camera_info_,
        [this](ArenaDevice&, const arena_camera_msgs::SetCameraInfo::Request& request,
               arena_camera_msgs::SetCameraInfo::Response& response) { this->applyCameraInfo(request.camera_info, response); });

    // A step hands the calls to the worker and sends what it answered: a call waits at most a period
    // for the worker, and the worker's answer at most a period for the step.
    this->services_.setRate(hypha::Hz(20.0));
    this->services_.start(Serve{this});
}

// setCameraInfoService of camera_info_manager: the camera info is the one that was sent, and it is
// stored in the file of camera_info_url, where the next start reads it. A camera info that is taken
// and not stored is a success = false that says why.
void ArenaCameraNode::applyCameraInfo(const sensor_msgs::CameraInfo& info, arena_camera_msgs::SetCameraInfo::Response& response)
{
    std::string name = this->calibration_ ? this->calibration_->camera_name : std::string{};
    if (name.empty()) {
        name = this->parameter_.camera_frame;
    }
    this->calibration_ = Calibration{info, name};
    this->info_ = info;
    this->info_.header.frame_id = this->parameter_.camera_frame;
    this->publishSettings();

    if (this->camera_info_path_.empty()) {
        response.success = false;
        response.status_message = "Error storing camera calibration: the parameter file has no camera_info_url";
        return;
    }
    const std::string error = writeCameraInfo(this->camera_info_path_, info, name);
    response.success = error.empty();
    response.status_message = error.empty() ? "Camera calibration stored in " + this->camera_info_path_
                                            : "Error storing camera calibration: " + error;
    if (!response.success) {
        HYPHA_LOG_WARN("{}", response.status_message);
    }
}

void ArenaCameraNode::started()
{
    if (this->calibration_) {
        HYPHA_LOG_INFO("Camera is calibrated");
    } else {
        HYPHA_LOG_INFO("Camera not calibrated");
    }
    this->worker_ = std::jthread([this](std::stop_token stop) { this->run(std::move(stop)); });
}

void ArenaCameraNode::run(std::stop_token stop)
{
    try {
        this->loop(stop);
    } catch (const std::exception& error) {
        this->failRun(error.what());
    }
    // However the loop ended, the services answer no more: what waits is refused.
    this->ready_ = false;
    this->refuseCommands("the camera is gone");
}

void ArenaCameraNode::loop(std::stop_token stop)
{
    ArenaDevice device(stop, this->parameter_.grab_timeout);
    if (!this->init(device, stop)) {
        return;
    }
    this->ready_ = true;

    const std::chrono::duration<double> period(1.0 / this->parameter_.frame_rate);
    HYPHA_LOG_INFO(
        "Start image grabbing if node connects to topic with a frame_rate of: {} Hz", this->parameter_.frame_rate
    );

    // As the rate of upstream's main loop: a turn that took longer than a period does not make up
    // the time it lost.
    auto next = std::chrono::steady_clock::now();
    while (!stop.stop_requested()) {
        if (!this->spin(device, stop)) {
            return;
        }
        next += std::chrono::duration_cast<std::chrono::steady_clock::duration>(period);
        const auto now = std::chrono::steady_clock::now();
        if (now > next + period) {
            next = now;
        } else if (!this->idle(device, stop, next - now)) {
            break;
        }
    }
}

bool ArenaCameraNode::init(ArenaDevice& device, std::stop_token stop)
{
    if (!this->waitForCamera(device, stop)) {
        return false;
    }

    // starting the grabbing procedure with the desired image-settings
    const std::optional<Stream> stream = device.startGrabbing(this->parameter_);
    if (!stream) {
        if (!stop.stop_requested()) {
            this->failRun("the camera did not start grabbing");  // upstream shut the node down
        }
        return false;
    }

    this->image_ = stream->image;
    this->image_.header.frame_id = this->parameter_.camera_frame;
    const uint64_t image_bytes = static_cast<uint64_t>(this->image_.height) * this->image_.step;
    if (image_bytes > this->image_max_bytes_) {
        this->failRun(
            "an image has " + std::to_string(image_bytes) + " bytes, more than image_max_bytes = "
            + std::to_string(this->image_max_bytes_)
        );
        return false;
    }

    // The calibration overrides the initial camera info, as the file at camera_info_url did.
    this->info_ = this->calibration_
        ? this->calibration_->info
        : uncalibratedCameraInfo(this->parameter_.camera_frame, stream->info_width, stream->info_height);
    this->info_.header.frame_id = this->parameter_.camera_frame;
    this->publishSettings();
    return true;
}

// Creating the camera, as initAndRegister did: it waits until a camera is present.
bool ArenaCameraNode::waitForCamera(ArenaDevice& device, std::stop_token stop)
{
    bool device_found = device.open(this->parameter_.device_user_id);

    if (device_found == false) {
        // wait and retry until a camera is present
        auto end = std::chrono::steady_clock::now() + 15s;
        while (!stop.stop_requested() && device_found == false) {
            device_found = device.open(this->parameter_.device_user_id);
            if (std::chrono::steady_clock::now() > end) {
                HYPHA_LOG_WARN("No camera present. Keep waiting ...");
                end = std::chrono::steady_clock::now() + 15s;
            }
            if (!device_found && !hypha::sleepFor(stop, 2s)) {
                break;
            }
        }
    } else {
        HYPHA_LOG_INFO("Camera {} is found!", this->parameter_.device_user_id);
    }

    return !stop.stop_requested();
}

bool ArenaCameraNode::spin(ArenaDevice& device, std::stop_token stop)
{
    if (device.isConnected() == false) {
        HYPHA_LOG_ERROR("Arena camera has been removed, trying to reset");
        this->ready_ = false;
        this->refuseCommands("the camera has been removed");
        device.close();
        if (!hypha::sleepFor(stop, 500ms) || !this->init(device, stop)) {  // half a second, unless the node stops
            return false;
        }
        this->ready_ = true;
        return true;
    }

    if (!this->sleeping_ && !this->nobodyListens() && !this->grabAndHandOver(device)) {
        HYPHA_LOG_INFO("did not get image");
    }
    return true;
}

void ArenaCameraNode::publishSettings()
{
    const std::lock_guard lock(this->frame_mutex_);
    this->sent_head_ = this->image_;
    this->sent_head_.data.clear();
    this->sent_info_ = this->info_;
}

// Only a counted zero is nobody: a count that is not available may be a subscriber (guide 10.4).
// The step sets it; the worker reads it.
bool ArenaCameraNode::nobodyListens() const
{
    return !this->wanted_.load();
}

// The image is copied once from the camera's buffer into the worker's, and once from there into the
// slot of the output in the step. A camera that keeps its buffer for the step to copy from would
// save the first (Hypha #935).
bool ArenaCameraNode::grabAndHandOver(ArenaDevice& device)
{
    if (!device.grabImage(this->image_)) {
        return false;
    }
    {
        const std::lock_guard lock(this->frame_mutex_);
        if (this->frame_.has_value()) {
            ++this->frames_dropped_;
        }
        Frame frame{this->image_.header.stamp, {}};
        frame.pixels.swap(this->image_.data);
        this->frame_ = std::move(frame);
    }
    // An error means the node is gone: the destructor ends this thread next.
    static_cast<void>(this->bell_.ring());
    return true;
}

void ArenaCameraNode::step(const hypha::CycleTime& /*time*/)
{
    const std::optional<size_t> images = this->image_raw_.subscriberCount();
    const std::optional<size_t> infos = this->camera_info_.subscriberCount();
    const bool                  nobody = images == 0U && infos == 0U;
    this->wanted_.store(!nobody);

    std::optional<Frame>    frame;
    sensor_msgs::Image      head;
    sensor_msgs::CameraInfo info;
    {
        const std::lock_guard lock(this->frame_mutex_);
        if (!this->frame_.has_value()) {
            return;
        }
        frame = std::move(this->frame_);
        this->frame_.reset();
        head = this->sent_head_;
        info = this->sent_info_;
    }
    const size_t bytes = static_cast<size_t>(head.height) * head.step;
    if (frame->pixels.size() != bytes) {
        HYPHA_LOG_WARN_THROTTLE(1.0, "an image of {} bytes is not the {} of the stream: dropped", frame->pixels.size(), bytes);
        return;
    }
    head.header.stamp = frame->stamp;
    // hypha port: the image is copied into the slot of the output; a slot refused sends it as a message.
    this->image_raw_.sendInPlace(head, bytes, [&frame, bytes](hypha::Loan<sensor_msgs::Image>& loan) {
        std::memcpy(loan.data().data(), frame->pixels.data(), bytes);
        return std::optional<size_t>(bytes);
    });
    // the stamp of the camera info is the stamp of the image
    info.header.stamp = frame->stamp;
    this->camera_info_.send(info);
}

}  // namespace arena_camera
