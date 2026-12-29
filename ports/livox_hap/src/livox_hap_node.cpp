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
 *              distribution (lddc.cpp) of livox_ros_driver2, as one application node.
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
#include <thread>
#include <variant>

HYPHA_LOG_MODULE_INIT("livox_lidar_publisher")

namespace {

using namespace livox_hap;

// What the SDK's threads hand to the worker: a packet of points or of IMU data.
using Handover = livox_hap::Handover<RawPacket, ImuData>;

class LivoxLidarPublisher final : public hypha::ApplicationNode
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
    {
    }

    // Stops the SDK, so that nothing is handed over any more, then the worker.
    ~LivoxLidarPublisher() override
    {
        if (this->sdk_running_) {
            LivoxLidarRemovePointCloudObserver(this->observer_);
            LivoxLidarSdkUninit();
        }
        this->handover_.stop();
        if (this->worker_.joinable()) {
            this->worker_.join();
        }
        HYPHA_LOG_INFO("hand-over: {} messages dropped", this->handover_.dropped());
    }

    // The publishers; an empty topic in [ports.outputs.<name>] leaves one off.
    void setup(hypha::Node& node) override
    {
        this->points_ = node.advertise<sensor_msgs::PointCloud2>(
            "points", hypha::optionalTopic,
            hypha::maxPayloadDynamic(PointCloud2Bytes(this->max_points_per_frame_))
        );
        this->custom_points_ = node.advertise<livox_ros_driver2::CustomMsg>(
            "custom_points", hypha::optionalTopic,
            hypha::maxPayloadDynamic(CustomMsgBytes(this->max_points_per_frame_))
        );
        this->imu_ = node.advertise<sensor_msgs::Imu>("imu", hypha::optionalTopic);
        if (!this->points_.enabled() && !this->custom_points_.enabled()) {
            throw hypha::ConfigError("hypha: no cloud output: set a topic in [ports.outputs.points] or [ports.outputs.custom_points]");
        }
        this->publish_imu_ = this->imu_.enabled();
    }

    void started(hypha::Node& /*node*/) override
    {
        HYPHA_LOG_INFO("Livox Ros Driver2 Version: {}", LIVOX_HAP_VERSION);
        this->initSdk();
        this->observer_ = LivoxLidarAddPointCloudObserver(onLidarPacket, this);
        SetLivoxLidarInfoChangeCallback(LidarBringUp::LidarInfoChangeCallback, &this->bring_up_);
        hypha::setState(hypha::waiting("the lidar is not sampling yet"));
        this->worker_ = std::thread(&LivoxLidarPublisher::serve, this);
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

    // The SDK's thread. Never waits: a full queue drops the oldest message of its kind.
    void handOver(Handover::Item message)
    {
        const bool displaced = this->handover_.push(std::move(message));
        if (displaced) {
            HYPHA_LOG_WARN_THROTTLE(
                1.0, "hand-over full: dropped the oldest message ({} so far)", this->handover_.dropped()
            );
        }
    }

    // The worker: the only user of the publishers once it runs. It is the thread
    // RawDataProcess of pub_handler.cpp, which also made the frames, and the poll threads of
    // driver_node.cpp, which published them.
    void serve()
    {
        try {
            while (std::optional<Handover::Item> message = this->handover_.pop()) {
                std::visit([this](auto& content) { this->process(content); }, *message);
            }
        } catch (const std::exception& error) {
            this->failRun(error.what());
        }
    }

    void process(const RawPacket& packet)
    {
        this->lidar_.PointCloudProcess(packet);
        std::optional<PointFrame> frame = this->lidar_.CheckTimer();
        if (frame.has_value() && this->bring_up_.IsSampling()) {
            this->publish(*frame);
            hypha::setState(hypha::ready());
        }
    }

    void process(const ImuData& imu_data)
    {
        if (this->bring_up_.IsSampling()) {
            this->send(this->imu_, ToImuMsg(imu_data, this->config_.frame_id));
        }
    }

    void publish(const PointFrame& frame)
    {
        // hypha port: the cloud is written once, into the slot of the publisher; a slot refused
        // sends it as a message.
        if (this->points_.enabled()) {
            std::optional<hypha::Loan<sensor_msgs::PointCloud2>> loan =
                LoanPointCloud2(this->points_, frame, this->config_.frame_id);
            if (loan.has_value()) {
                this->send(this->points_, std::move(*loan));
            } else {
                this->send(this->points_, ToPointCloud2(frame, this->config_.frame_id));
            }
        }
        if (this->custom_points_.enabled()) {
            this->send(
                this->custom_points_,
                ToCustomMsg(frame, this->config_.lidar_config.handle, this->config_.frame_id)
            );
        }
    }

    template <typename Message, typename Sent>
    void send(hypha::Publisher<Message>& publisher, Sent&& message)
    {
        if (!publisher.publish(std::forward<Sent>(message))) {
            HYPHA_LOG_WARN_THROTTLE(
                1.0, "{} not sent: {}", publisher.topic(), publisher.lastPublishStatus().name()
            );
        }
    }

    DriverConfig                                    config_;
    uint32_t                                        max_points_per_frame_;
    Handover                                        handover_;
    LidarBringUp                                    bring_up_;
    LidarPubHandler                                 lidar_;
    hypha::Publisher<sensor_msgs::PointCloud2>      points_;
    hypha::Publisher<livox_ros_driver2::CustomMsg>  custom_points_;
    hypha::Publisher<sensor_msgs::Imu>              imu_;
    bool                                            publish_imu_ = false;
    bool                                            sdk_running_ = false;
    uint16_t                                        observer_ = 0;
    std::thread                                     worker_;
};

}  // namespace

int main(int argc, char** argv)
{
    return hypha::runNode<LivoxLidarPublisher>(argc, argv, "livox_lidar_publisher");
}
