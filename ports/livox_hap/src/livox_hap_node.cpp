//
// The MIT License (MIT)
//
// Copyright (c) 2022 Livox. All rights reserved.
//
// Permission is hereby granted, free of charge, to any person obtaining a copy
// of this software and associated documentation files (the "Software"), to deal
// in the Software without restriction, including without limitation the rights
// to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
// copies of the Software, and to permit persons to whom the Software is
// furnished to do so, subject to the following conditions:
//
// The above copyright notice and this permission notice shall be included in
// all copies or substantial portions of the Software.
//
// THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
// IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
// FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
// AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
// LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
// OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
// SOFTWARE.
//

/*
 * File: livox_hap_node.cpp
 * Description: The Livox HAP driver node. The node (livox_ros_driver2.cpp), its poll threads
 *              (driver_node.cpp), the lidar data source (lds_lidar.cpp, lds.cpp) and the data
 *              distribution (lddc.cpp) of livox_ros_driver2, as one node with a bell.
 */

#include <hypha/hypha.h>

#include <livox_ros_driver2/CustomMsg.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>

#include "livox_hap/driver_config.h"
#include "livox_hap/handover.h"
#include "livox_hap/lidar_bring_up.h"
#include "livox_hap/lidar_pub_handler.h"
#include "livox_hap/to_ros_msg.h"

#include <livox_lidar_api.h>

#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <optional>
#include <variant>

HYPHA_LOG_MODULE_INIT("livox_lidar_publisher")

namespace {

using namespace livox_hap;

// What the SDK's threads hand to the worker: a packet of points or of IMU data.
using Handover = livox_hap::Handover<RawPacket, ImuData>;

// The most IMU samples one step sends: the bound of the IMU output.
constexpr uint32_t kImuPerStep = 64;

// The node: the SDK's data thread queues what it hears and rings the bell; the step is the only
// thread that calls hypha. It takes the packets from the queue, makes the frames from them
// (LidarPubHandler, the poll threads and the pub_handler.cpp thread of upstream) and writes
// each frame straight into the slot of its output.
class LivoxLidarPublisher final : public hypha::Node
{
  public:
    // The bus is not joined yet: read and check the parameters.
    LivoxLidarPublisher()
        : config_(readDriverConfig())
        , max_points_per_frame_(
              hypha::config().required<uint32_t>("max_points_per_frame", hypha::constraints::range(1, 1 << 24))
          )
        , handover_(hypha::config().required<uint32_t>("handover_depth", hypha::constraints::range(1, 1 << 20)))
        , bring_up_(config_.lidar_config)
        , lidar_(extrinsicOf(config_.lidar_config), config_.publish_freq)
        // The publishers; an empty topic in [ports.outputs.<name>] leaves one off.
        , points_(
              *this, "points", hypha::optionalTopic,
              hypha::maxPayloadDynamic(PointCloud2Bytes(max_points_per_frame_))
          )
        , custom_points_(
              *this, "custom_points", hypha::optionalTopic,
              hypha::maxPayloadDynamic(CustomMsgBytes(max_points_per_frame_))
          )
        , imu_(*this, "imu", hypha::optionalTopic, hypha::perStep(kImuPerStep))
    {
    }

    // Stops the SDK, so that nothing is handed over or rung any more.
    ~LivoxLidarPublisher() override
    {
        if (this->sdk_running_) {
            LivoxLidarRemovePointCloudObserver(this->observer_);
            LivoxLidarSdkUninit();
        }
        HYPHA_LOG_INFO("hand-over: {} messages dropped", this->handover_.dropped());
    }

    // The step runs on each ring of the bell, which the SDK's thread gives after a packet.
    void setup() override
    {
        this->bell_ = this->addBell();
    }

    void started() override
    {
        if (!this->points_.enabled() && !this->custom_points_.enabled()) {
            throw hypha::ConfigError("hypha: no cloud output: set a topic in [ports.outputs.points] or [ports.outputs.custom_points]");
        }
        this->publish_imu_ = this->imu_.enabled();
        HYPHA_LOG_INFO("Livox Ros Driver2 Version: {}", LIVOX_HAP_VERSION);
        this->initSdk();
        this->observer_ = LivoxLidarAddPointCloudObserver(onLidarPacket, this);
        SetLivoxLidarInfoChangeCallback(LidarBringUp::LidarInfoChangeCallback, &this->bring_up_);
    }

    // It takes the queued messages in arrival order. A step ends at its first frame, or at the
    // bound of its IMU output; what is left is for the next step, which a ring of the bell asks for.
    void step(const hypha::CycleTime& /*time*/) override
    {
        uint32_t imu_samples = 0;
        bool     frame_sent = false;
        while (!frame_sent && imu_samples < kImuPerStep) {
            std::optional<Handover::Item> message = this->handover_.tryPop();
            if (!message.has_value()) {
                return;
            }
            if (std::holds_alternative<ImuData>(*message)) {
                imu_samples += this->process(std::get<ImuData>(*message)) ? 1U : 0U;
            } else {
                frame_sent = this->process(std::get<RawPacket>(*message));
            }
        }
        if (this->handover_.pending() > 0U) {
            static_cast<void>(this->bell_.ring());
        }
    }

  private:
    // The SDK reads its network configuration from a JSON file only: the node writes one from
    // its parameters, and the SDK has read it when LivoxLidarSdkInit returns.
    void initSdk()
    {
        const std::filesystem::path path =
            std::filesystem::temp_directory_path() / ("livox_hap_" + std::to_string(getpid()) + ".json");
        std::ofstream(path) << toSdkConfig(this->config_);
        this->sdk_running_ = LivoxLidarSdkInit(path.c_str());
        std::filesystem::remove(path);
        if (!this->sdk_running_) {
            throw hypha::ConfigError("hypha: the SDK did not initialise: check host_net_info; its log says why");
        }
    }

    // The SDK calls it on its data thread for every packet of every lidar it hears.
    static void onLidarPacket(
        uint32_t handle, const uint8_t /*dev_type*/, LivoxLidarEthernetPacket* packet, void* client_data
    )
    {
        static_cast<LivoxLidarPublisher*>(client_data)->onLidarPacket(handle, *packet);
    }

    // A lidar that the configuration does not name is never sampling, so its data is not used.
    void onLidarPacket(uint32_t handle, const LivoxLidarEthernetPacket& packet)
    {
        if (handle != this->config_.lidar_config.handle) {
            return;
        }
        if (packet.data_type == kLivoxLidarImuData) {
            std::optional<ImuData> imu_data = this->publish_imu_ ? ToImuData(packet) : std::nullopt;
            if (imu_data.has_value()) {
                this->handOver(*imu_data);
            }
        } else {
            std::optional<RawPacket> raw_packet = ToRawPacket(packet);
            if (raw_packet.has_value()) {
                this->handOver(std::move(*raw_packet));
            }
        }
    }

    // The SDK's thread. Never waits: a full queue drops the oldest message of its kind. The
    // ring answers an error only when the node is gone, which the SDK's stop in the destructor
    // follows.
    void handOver(Handover::Item message)
    {
        const bool displaced = this->handover_.push(std::move(message));
        if (displaced) {
            HYPHA_LOG_WARN_THROTTLE(
                1.0, "hand-over full: dropped the oldest message ({} so far)", this->handover_.dropped()
            );
        }
        static_cast<void>(this->bell_.ring());
    }

    // @return True when the packet completed a frame, which went out.
    bool process(const RawPacket& packet)
    {
        this->lidar_.PointCloudProcess(packet);
        std::optional<PointFrame> frame = this->lidar_.CheckTimer();
        if (frame.has_value() && this->bring_up_.IsSampling()) {
            this->publish(*frame);
            return true;
        }
        return false;
    }

    // @return True when a sample went out.
    bool process(const ImuData& imu_data)
    {
        if (!this->bring_up_.IsSampling()) {
            return false;
        }
        this->imu_.send(ToImuMsg(imu_data, this->config_.frame_id));
        return true;
    }

    void publish(const PointFrame& frame)
    {
        // An output fails the step for a message above its bound: a frame above max_points_per_frame
        // is counted and left out here, and the node runs on.
        if (frame.points.size() > this->max_points_per_frame_) {
            HYPHA_LOG_WARN_THROTTLE(
                1.0, "points not sent: TooLarge ({} points, max_points_per_frame is {})", frame.points.size(),
                this->max_points_per_frame_
            );
            return;
        }
        // hypha port: the cloud is written once, into the slot of the output.
        if (this->points_.enabled()) {
            SendPointCloud2(this->points_, frame, this->config_.frame_id);
        }
        if (this->custom_points_.enabled()) {
            this->custom_points_.send(
                ToCustomMsg(frame, this->config_.lidar_config.handle, this->config_.frame_id)
            );
        }
    }

    DriverConfig                                    config_;
    uint32_t                                        max_points_per_frame_;
    Handover                                        handover_;
    LidarBringUp                                    bring_up_;
    LidarPubHandler                                 lidar_;
    Output<sensor_msgs::PointCloud2>                points_;
    Output<livox_ros_driver2::CustomMsg>            custom_points_;
    Output<sensor_msgs::Imu>                        imu_;
    hypha::Bell                                     bell_;
    bool                                            publish_imu_ = false;
    bool                                            sdk_running_ = false;
    uint16_t                                        observer_ = 0;
};

}  // namespace

int main(int argc, char** argv)
{
    return hypha::runNode<LivoxLidarPublisher>(argc, argv, "livox_lidar_publisher");
}
