/************************************************************************************************
  Copyright(C)2023 Hesai Technology Co., Ltd.
  All code in this repository is released under the terms of the following [Modified BSD License.]
  Modified BSD License:
  Redistribution and use in source and binary forms,with or without modification,are permitted 
  provided that the following conditions are met:
  *Redistributions of source code must retain the above copyright notice,this list of conditions 
   and the following disclaimer.
  *Redistributions in binary form must reproduce the above copyright notice,this list of conditions and 
   the following disclaimer in the documentation and/or other materials provided with the distribution.
  *Neither the names of the University of Texas at Austin,nor Austin Robot Technology,nor the names of 
   other contributors maybe used to endorse or promote products derived from this software without 
   specific prior written permission.
  THIS SOFTWARE IS PROVIDED BY THE COPYRIGH THOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED 
  WARRANTIES,INCLUDING,BUT NOT LIMITED TO,THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A 
  PARTICULAR PURPOSE ARE DISCLAIMED.IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR 
  ANY DIRECT,INDIRECT,INCIDENTAL,SPECIAL,EXEMPLARY,OR CONSEQUENTIAL DAMAGES(INCLUDING,BUT NOT LIMITED TO,
  PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;LOSS OF USE,DATA,OR PROFITS;OR BUSINESS INTERRUPTION)HOWEVER 
  CAUSED AND ON ANY THEORY OF LIABILITY,WHETHER IN CONTRACT,STRICT LIABILITY,OR TORT(INCLUDING NEGLIGENCE 
  OR OTHERWISE)ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,EVEN IF ADVISED OF THE POSSIBILITY OF 
  SUCHDAMAGE.
************************************************************************************************/

/*
 * File: hesai_ros_driver_node.cpp
 * Description: Hesai sdk node for CPU. The node (hesai_ros_driver_node.cc), its manager
 *              (node_manager.cc) and the source driver (source_driver_ros1.hpp) of
 *              HesaiLidar_ROS_2.0, as one application node
 */

#include <hypha/hypha.h>

#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/UInt8MultiArray.h>
#include "hesai_ros_driver/LossPacket.h"
#include "hesai_ros_driver/Ptp.h"
#include "hesai_ros_driver/UdpFrame.h"
#include "hesai_ros_driver/UdpPacket.h"

#include "hesai_lidar/handover.h"
#include "hesai_lidar/qos.h"
#include "hesai_lidar/read_driver_param.h"
#include "hesai_lidar/to_ros_msg.h"

#include "Version.h"
#include "hesai_lidar_sdk.hpp"

#include <atomic>
#include <chrono>
#include <functional>
#include <optional>
#include <thread>
#include <tuple>
#include <variant>

HYPHA_LOG_MODULE_INIT("hesai_ros_driver_node")

namespace {

using namespace hesai::lidar;

// What the SDK's threads hand to the worker: a message for one of the publishers.
using Handover = hesai_lidar::Handover<
    sensor_msgs::PointCloud2, sensor_msgs::Imu, hesai_ros_driver::LossPacket, hesai_ros_driver::Ptp,
    std_msgs::UInt8MultiArray, hesai_ros_driver::UdpFrame, hesai_ros_driver::UdpPacket>;

class HesaiDriverNode final : public hypha::ApplicationNode
{
  public:
    // The bus is not joined yet: read and check the parameters.
    HesaiDriverNode()
        : driver_param_(hesai_lidar::readDriverParam())
        , frame_id_(hypha::config().optional<std::string>("frame_id", "hesai_lidar"))
        , cloud_max_bytes_(
              hypha::config().required<uint64_t>("cloud_max_bytes", hypha::constraints::range(1, 1 << 30))
          )
        , pcap_end_wait_(std::chrono::seconds(
              hypha::config().optional<int>("pcap_end_wait_s", 3, hypha::constraints::range(1, 3600))
          ))
        , handover_(
              hypha::config().required<uint32_t>("handover_depth", hypha::constraints::range(1, 1024))
          )
    {
    }

    // Stops the worker, then (the last member) the SDK's threads.
    ~HesaiDriverNode() override
    {
        this->handover_.stop();
        // A Start() still waiting for the first packet returns when the init is stopped. The
        // SDK's init thread takes the stop back when it only begins after it (it sets
        // init_running again), so the stop is repeated until Start() has returned.
        while (this->worker_.joinable() && this->waiting_for_the_lidar_) {
            this->sdk_.lidar_ptr_->StopInit();
            std::this_thread::sleep_for(std::chrono::milliseconds(10));
        }
        if (this->worker_.joinable()) {
            this->worker_.join();
        }
        HYPHA_LOG_INFO("hand-over: {} messages dropped", this->handover_.dropped());
    }

    // The publishers; an empty topic in [ports.outputs.<name>] leaves one off.
    void setup(hypha::Node& node) override
    {
        const hypha::MaxPayloadDynamic cloudBound = hypha::maxPayloadDynamic(this->cloud_max_bytes_);
        this->outputs_ = Outputs{
            node.advertise<sensor_msgs::PointCloud2>("points", hypha::optionalTopic, cloudBound),
            node.advertise<sensor_msgs::Imu>("imu", hypha::optionalTopic),
            node.advertise<hesai_ros_driver::LossPacket>("packet_loss", hypha::optionalTopic),
            node.advertise<hesai_ros_driver::Ptp>("ptp", hypha::optionalTopic, hypha::latched),
            node.advertise<std_msgs::UInt8MultiArray>(
                "correction", hypha::optionalTopic, hypha::latched
            ),
            node.advertise<hesai_ros_driver::UdpFrame>("packets", hypha::optionalTopic),
            node.advertise<hesai_ros_driver::UdpPacket>("every_packet", hypha::optionalTopic)};
    }

    void started(hypha::Node& /*node*/) override
    {
        HYPHA_LOG_INFO(
            "-------- Hesai Lidar ROS V{}.{}.{} --------", VERSION_MAJOR, VERSION_MINOR, VERSION_TINY
        );
        this->registerCallbacks();
        this->driver_param_.decoder_param.enable_parser_thread = true;
        if (!this->sdk_.Init(this->driver_param_)) {
            throw hypha::ConfigError("hypha: Driver Initialize Error....");
        }
        this->worker_ = std::thread(&HesaiDriverNode::serve, this);
    }

  private:
    using Outputs = std::tuple<
        hypha::Publisher<sensor_msgs::PointCloud2>, hypha::Publisher<sensor_msgs::Imu>,
        hypha::Publisher<hesai_ros_driver::LossPacket>, hypha::Publisher<hesai_ros_driver::Ptp>,
        hypha::Publisher<std_msgs::UInt8MultiArray>, hypha::Publisher<hesai_ros_driver::UdpFrame>,
        hypha::Publisher<hesai_ros_driver::UdpPacket>>;

    template <typename Message>
    hypha::Publisher<Message>& output()
    {
        return std::get<hypha::Publisher<Message>>(this->outputs_);
    }

    // The SDK's callbacks, one for each output the parameter file leaves on. The SDK calls them
    // on its own thread: they convert the data and hand the message over.
    void registerCallbacks()
    {
        const bool from_lidar = this->driver_param_.input_param.source_type == DATA_FROM_LIDAR;
        if (this->output<sensor_msgs::PointCloud2>().enabled()) {
            this->sdk_.RegRecvCallback(std::bind_front(&HesaiDriverNode::onPointCloud, this));
        }
        if (this->output<sensor_msgs::Imu>().enabled()) {
            this->sdk_.RegRecvCallback(std::bind_front(&HesaiDriverNode::onImu, this));
        }
        if (this->output<hesai_ros_driver::UdpFrame>().enabled()) {
            this->sdk_.RegRecvCallback(std::bind_front(&HesaiDriverNode::onPacketFrame, this));
        }
        if (this->output<hesai_ros_driver::UdpPacket>().enabled()) {
            this->sdk_.RegRecvCallback(std::bind_front(&HesaiDriverNode::onPacket, this));
        }
        if (this->output<hesai_ros_driver::LossPacket>().enabled()) {
            this->sdk_.RegRecvCallback(std::bind_front(&HesaiDriverNode::onPacketLoss, this));
        }
        if (from_lidar && this->output<std_msgs::UInt8MultiArray>().enabled()) {
            this->sdk_.RegRecvCallback(std::bind_front(&HesaiDriverNode::onCorrection, this));
        }
        if (from_lidar && this->output<hesai_ros_driver::Ptp>().enabled()) {
            this->sdk_.RegRecvCallback(std::bind_front(&HesaiDriverNode::onPtp, this));
        }
    }

    // Used to publish point clouds through 'points'
    // hypha port: the cloud is written once, into the slot of the publisher, and published from
    // the SDK's thread, which alone publishes clouds; a slot refused sends it as a message.
    void onPointCloud(const LidarDecodedFrame<LidarPointXYZIRT>& msg)
    {
        hypha::Publisher<sensor_msgs::PointCloud2>& publisher = this->output<sensor_msgs::PointCloud2>();
        if (!hesai_lidar::PublishRosMsg(publisher, msg, this->frame_id_)) {
            this->send(hesai_lidar::ToRosMsg(msg, this->frame_id_));
        }
    }

    // Used to publish the imu packet through 'imu'
    void onImu(const LidarImuData& msg)
    {
        this->handOver(hesai_lidar::ToRosMsg(msg, this->frame_id_));
    }

    // Used to publish the original packets of a frame through 'packets'
    void onPacketFrame(const UdpFrame_t& msg, double timestamp)
    {
        this->handOver(hesai_lidar::ToRosMsg(msg, timestamp, this->frame_id_));
    }

    // Publish raw data packets, sending them one by one through 'every_packet'
    void onPacket(const UdpPacket& msg, double timestamp)
    {
        this->handOver(hesai_lidar::ToRosMsg(msg, timestamp));
    }

    // Used to publish the Packet loss condition through 'packet_loss'
    void onPacketLoss(const uint32_t& total_packet_count, const uint32_t& total_packet_loss_count)
    {
        this->handOver(hesai_lidar::ToRosMsg(total_packet_count, total_packet_loss_count));
    }

    // Used to publish the Correction file through 'correction'
    void onCorrection(const u8Array_t& msg)
    {
        this->handOver(hesai_lidar::ToRosMsg(msg));
    }

    // Used to publish the PTP lock offset and status through 'ptp'
    void onPtp(const uint8_t& ptp_lock_offset, const u8Array_t& ptp_status)
    {
        this->handOver(hesai_lidar::ToRosMsg(ptp_lock_offset, ptp_status));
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

    // The worker: the only user of the publishers once it runs. Start() waits for the first
    // packet of a lidar, so it is here and not in started(): the node reports its state and ends
    // on Ctrl-C meanwhile. The upstream main loop waited for the end of the pcap; here the node
    // stops when the pcap has ended and nothing arrived for pcap_end_wait_s.
    void serve()
    {
        this->sdk_.Start();
        this->waiting_for_the_lidar_ = false;
        const bool failed = this->sdk_.lidar_ptr_->GetInitFinish(FailInit);
        if (failed && !this->handover_.stopped()) {
            this->failRun("the driver did not initialise; the SDK log says why");
            return;
        }
        for (;;) {
            const std::optional<Handover::Item> message =
                this->handover_.popFor(this->pcap_end_wait_);
            if (message.has_value()) {
                std::visit([this](const auto& content) { this->send(content); }, *message);
            } else if (this->handover_.stopped()) {
                return;
            } else if (this->sdk_.lidar_ptr_->IsPlayEnded()) {
                HYPHA_LOG_INFO("pcap end, we will close the node");
                hypha::requestStop();
            }
        }
    }

    template <typename Message>
    void send(const Message& message)
    {
        hypha::Publisher<Message>& publisher = this->output<Message>();
        if (!publisher.publish(message)) {
            HYPHA_LOG_WARN_THROTTLE(
                1.0, "{} not sent: {}", publisher.topic(), publisher.lastPublishStatus().name()
            );
        }
    }

    DriverParam          driver_param_;
    std::string          frame_id_;
    uint64_t             cloud_max_bytes_;
    std::chrono::seconds pcap_end_wait_;
    Handover             handover_;
    Outputs              outputs_;
    std::thread          worker_;
    std::atomic<bool>    waiting_for_the_lidar_{true};
    // Last: the SDK's threads call back into the members above until it is destroyed.
    HesaiLidarSdk<LidarPointXYZIRT> sdk_;
};

}  // namespace

int main(int argc, char** argv)
{
    return hypha::runNode<HesaiDriverNode>(argc, argv, "hesai_ros_driver_node");
}
