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
// application node. The camera and the publishers belong to the worker thread.

#include "arena_camera/arena_camera_node.h"

#include <chrono>

#include "arena_camera/camera_info.h"
#include "arena_camera/qos.h"
#include "arena_camera/stop_sleep.h"

HYPHA_LOG_MODULE_INIT("arena_camera")

namespace arena_camera {

namespace {

using namespace std::chrono_literals;

// What an Image takes besides its pixels: the header, the encoding and the sizes.
constexpr uint64_t kImageOverheadBytes = 4096;

template <typename Message>
void send(hypha::Publisher<Message>& publisher, const Message& message)
{
    if (!publisher.publish(message)) {
        HYPHA_LOG_WARN_THROTTLE(1.0, "{} not sent: {}", publisher.topic(), publisher.lastPublishStatus().name());
    }
}

}  // namespace

ArenaCameraNode::ArenaCameraNode()
    : parameter_(readCameraParameter())
    , calibration_(readCalibration())
    , image_max_bytes_(hypha::config().required<uint64_t>("image_max_bytes", hypha::constraints::range(1, 1'000'000'000)))
{
}

ArenaCameraNode::~ArenaCameraNode()
{
    this->worker_.request_stop();
    if (this->worker_.joinable()) {
        this->worker_.join();
    }
}

void ArenaCameraNode::setup(hypha::Node& node)
{
    this->image_raw_ = node.advertise<sensor_msgs::Image>(
        "image_raw", hypha::maxPayloadDynamic(this->image_max_bytes_ + kImageOverheadBytes)
    );
    this->camera_info_ = node.advertise<sensor_msgs::CameraInfo>("camera_info");
}

void ArenaCameraNode::started(hypha::Node& /*node*/)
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
        ArenaDevice device(stop, this->parameter_.grab_timeout);
        if (!this->init(device, stop)) {
            return;
        }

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
            } else if (!sleepFor(stop, next - now)) {
                break;
            }
        }
    } catch (const std::exception& error) {
        this->failRun(error.what());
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
    this->info_ = this->calibration_.value_or(
        uncalibratedCameraInfo(this->parameter_.camera_frame, stream->info_width, stream->info_height)
    );
    this->info_.header.frame_id = this->parameter_.camera_frame;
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
            if (!device_found) {
                sleepFor(stop, 2s);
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
        device.close();
        sleepFor(stop, 500ms);  // sleep for half a second
        return this->init(device, stop);
    }

    if (!this->nobodyListens() && !this->grabAndPublish(device)) {
        HYPHA_LOG_INFO("did not get image");
    }
    return true;
}

// Only a counted zero is nobody: a count that is not available may be a subscriber (guide 10.4).
bool ArenaCameraNode::nobodyListens() const
{
    return this->image_raw_.subscriberCount() == 0U && this->camera_info_.subscriberCount() == 0U;
}

// hypha port: the image is copied once, from the camera's buffer into the publisher's slot
// (a loan, Hypha #255); a loan refused copies it into a message as before, and loses no frame.
bool ArenaCameraNode::grabAndPublish(ArenaDevice& device)
{
    const size_t bytes = static_cast<size_t>(this->image_.height) * this->image_.step;
    auto         loan = this->image_raw_.loan(this->image_, bytes);
    if (!loan) {
        sensor_msgs::Image image = this->image_;
        if (!device.grabImage(image)) {
            return false;
        }
        send(this->image_raw_, image);
        this->publishInfo(image.header.stamp);
        return true;
    }
    if (!device.grabImage(loan->message(), loan->data())) {
        return false;
    }
    const hypha_msgs::RosTime stamp = loan->message().header.stamp;
    if (!this->image_raw_.publish(std::move(*loan))) {
        HYPHA_LOG_WARN_THROTTLE(
            1.0, "{} not sent: {}", this->image_raw_.topic(), this->image_raw_.lastPublishStatus().name()
        );
    }
    this->publishInfo(stamp);
    return true;
}

void ArenaCameraNode::publishInfo(const hypha_msgs::RosTime& stamp)
{
    // the stamp of the camera info is the stamp of the image
    this->info_.header.stamp = stamp;
    send(this->camera_info_, this->info_);
}

}  // namespace arena_camera
