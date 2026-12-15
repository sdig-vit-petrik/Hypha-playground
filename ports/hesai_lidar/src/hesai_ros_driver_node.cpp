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
 *              HesaiLidar_ROS_2.0, as one node with a bell
 */

#include <hypha/handover.h>
#include <hypha/hypha.h>
#include <ros/serialization.h>

#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/UInt8MultiArray.h>
#include "hesai_ros_driver/LossPacket.h"
#include "hesai_ros_driver/Ptp.h"
#include "hesai_ros_driver/UdpFrame.h"
#include "hesai_ros_driver/UdpPacket.h"

#include "hesai_lidar/read_driver_param.h"
#include "hesai_lidar/to_ros_msg.h"

#include "Version.h"
#include "hesai_lidar_sdk.hpp"

#include <array>
#include <atomic>
#include <cstring>
#include <chrono>
#include <functional>
#include <optional>
#include <thread>
#include <type_traits>
#include <utility>
#include <variant>
#include <vector>

HYPHA_LOG_MODULE_INIT("hesai_ros_driver_node")

namespace {

using namespace hesai::lidar;

// What the SDK's threads hand to the worker: a message for one of the publishers.
using Handover = hypha::Handover<
    sensor_msgs::PointCloud2, sensor_msgs::Imu, hesai_ros_driver::LossPacket, hesai_ros_driver::Ptp,
    std_msgs::UInt8MultiArray, hesai_ros_driver::UdpFrame, hesai_ros_driver::UdpPacket>;

// The most messages of one kind that one step sends: the bound of its output. A cloud and a frame of
// packets are large, so one of them; the others are small.
constexpr uint32_t kSmallPerStep = 16;

class HesaiDriverNode final : public hypha::Node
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
              hypha::config().required<uint32_t>("handover_depth", hypha::constraints::range(1, 1024)),
              this->stopToken()
          )
        // The publishers; an empty topic in [ports.outputs.<name>] leaves one off.
        , points_(*this, "points", optionalTopic, maxPayloadDynamic(cloud_max_bytes_), perStep(1))
        , imu_(*this, "imu", optionalTopic, perStep(kSmallPerStep))
        , packet_loss_(*this, "packet_loss", optionalTopic, perStep(kSmallPerStep))
        , ptp_(*this, "ptp", optionalTopic, latched, perStep(kSmallPerStep))
        , correction_(*this, "correction", optionalTopic, latched, perStep(kSmallPerStep))
        , packets_(*this, "packets", optionalTopic, perStep(1))
        , every_packet_(*this, "every_packet", optionalTopic, perStep(kSmallPerStep))
    {
    }

    // The stop of the run (requested before this destructor) ends the start of the SDK that waits for
    // a lidar; then the SDK's threads stop (the last member).
    ~HesaiDriverNode() override
    {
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

    // The callbacks of the SDK's threads ring this bell. The node ends at the end of a pcap, which a
    // step sees: after pcap_end_wait_s without a message a fallback step runs.
    void setup() override
    {
        this->bell_ = this->addBell(hypha::Duration::fromSeconds(static_cast<double>(this->pcap_end_wait_.count())));
        this->handover_.attach(this->bell_);
    }

    void started() override
    {
        HYPHA_LOG_INFO(
            "-------- Hesai Lidar ROS V{}.{}.{} --------", VERSION_MAJOR, VERSION_MINOR, VERSION_TINY
        );
        this->registerCallbacks();
        this->driver_param_.decoder_param.enable_parser_thread = true;
        if (!this->sdk_.Init(this->driver_param_)) {
            throw hypha::ConfigError("hypha: Driver Initialize Error....");
        }
        this->sdk_started_ = true;
        this->worker_ = std::thread(&HesaiDriverNode::serve, this);
    }

    // The only thread that calls hypha: it sends what the SDK's threads handed over, in the order
    // they arrived. An output has a bound for one step: a message past it waits for the next step,
    // which the bell asks for.
    void step(const hypha::CycleTime& time) override
    {
        std::array<uint32_t, std::variant_size_v<Handover::Item>> sent{};
        for (;;) {
            std::optional<Handover::Item> message =
                this->held_.has_value() ? std::exchange(this->held_, std::nullopt) : this->handover_.tryPop();
            if (!message.has_value()) {
                break;
            }
            const size_t kind = message->index();
            const bool   accepted = std::visit(
                [this, &sent, kind](auto& content) { return this->send(content, sent[kind]); }, *message
            );
            if (!accepted) {
                this->held_ = std::move(message);
                static_cast<void>(this->bell_.ring());
                return;
            }
        }
        // A silence of pcap_end_wait_s: the step has no message. The upstream main loop waited for
        // the end of the pcap; here the node stops when the pcap has ended and nothing arrived.
        if (!time.atBell && this->sdk_started_ && this->sdk_.lidar_ptr_->IsPlayEnded()) {
            HYPHA_LOG_INFO("pcap end, we will close the node");
            hypha::requestStop();
        }
    }

  private:
    template <typename Message>
    Output<Message>& output()
    {
        if constexpr (std::is_same_v<Message, sensor_msgs::PointCloud2>) {
            return this->points_;
        } else if constexpr (std::is_same_v<Message, sensor_msgs::Imu>) {
            return this->imu_;
        } else if constexpr (std::is_same_v<Message, hesai_ros_driver::LossPacket>) {
            return this->packet_loss_;
        } else if constexpr (std::is_same_v<Message, hesai_ros_driver::Ptp>) {
            return this->ptp_;
        } else if constexpr (std::is_same_v<Message, std_msgs::UInt8MultiArray>) {
            return this->correction_;
        } else if constexpr (std::is_same_v<Message, hesai_ros_driver::UdpFrame>) {
            return this->packets_;
        } else {
            static_assert(std::is_same_v<Message, hesai_ros_driver::UdpPacket>);
            return this->every_packet_;
        }
    }

    // The SDK's callbacks, one for each output the parameter file leaves on. The SDK calls them
    // on its own thread: they convert the data and hand the message over.
    void registerCallbacks()
    {
        const bool from_lidar = this->driver_param_.input_param.source_type == DATA_FROM_LIDAR;
        if (this->points_.enabled()) {
            this->sdk_.RegRecvCallback(std::bind_front(&HesaiDriverNode::onPointCloud, this));
        }
        if (this->imu_.enabled()) {
            this->sdk_.RegRecvCallback(std::bind_front(&HesaiDriverNode::onImu, this));
        }
        if (this->packets_.enabled()) {
            this->sdk_.RegRecvCallback(std::bind_front(&HesaiDriverNode::onPacketFrame, this));
        }
        if (this->every_packet_.enabled()) {
            this->sdk_.RegRecvCallback(std::bind_front(&HesaiDriverNode::onPacket, this));
        }
        if (this->packet_loss_.enabled()) {
            this->sdk_.RegRecvCallback(std::bind_front(&HesaiDriverNode::onPacketLoss, this));
        }
        if (from_lidar && this->correction_.enabled()) {
            this->sdk_.RegRecvCallback(std::bind_front(&HesaiDriverNode::onCorrection, this));
        }
        if (from_lidar && this->ptp_.enabled()) {
            this->sdk_.RegRecvCallback(std::bind_front(&HesaiDriverNode::onPtp, this));
        }
    }

    // Used to publish point clouds through 'points'
    // hypha port: the SDK reuses its frame once the callback returns, so the cloud is converted into
    // a message here and handed over; the step copies its points into the slot of the output.
    void onPointCloud(const LidarDecodedFrame<LidarPointXYZIRT>& msg)
    {
        this->handover_.push(hesai_lidar::ToRosMsg(msg, this->frame_id_));
    }

    // Used to publish the imu packet through 'imu'
    void onImu(const LidarImuData& msg)
    {
        this->handover_.push(hesai_lidar::ToRosMsg(msg, this->frame_id_));
    }

    // Used to publish the original packets of a frame through 'packets'
    void onPacketFrame(const UdpFrame_t& msg, double timestamp)
    {
        this->handover_.push(hesai_lidar::ToRosMsg(msg, timestamp, this->frame_id_));
    }

    // Publish raw data packets, sending them one by one through 'every_packet'
    void onPacket(const UdpPacket& msg, double timestamp)
    {
        this->handover_.push(hesai_lidar::ToRosMsg(msg, timestamp));
    }

    // Used to publish the Packet loss condition through 'packet_loss'
    void onPacketLoss(const uint32_t& total_packet_count, const uint32_t& total_packet_loss_count)
    {
        this->handover_.push(hesai_lidar::ToRosMsg(total_packet_count, total_packet_loss_count));
    }

    // Used to publish the Correction file through 'correction'
    void onCorrection(const u8Array_t& msg)
    {
        this->handover_.push(hesai_lidar::ToRosMsg(msg));
    }

    // Used to publish the PTP lock offset and status through 'ptp'
    void onPtp(const uint8_t& ptp_lock_offset, const u8Array_t& ptp_status)
    {
        this->handover_.push(hesai_lidar::ToRosMsg(ptp_lock_offset, ptp_status));
    }

    // The worker: Start() waits for the first packet of a lidar, so it is here and not in started(): the
    // node reports its state and ends on Ctrl-C meanwhile. It calls no hypha function but failRun().
    void serve()
    {
        this->sdk_.Start();
        this->waiting_for_the_lidar_ = false;
        const bool failed = this->sdk_.lidar_ptr_->GetInitFinish(FailInit);
        if (failed && !this->handover_.stopped()) {
            this->failRun("the driver did not initialise; the SDK log says why");
        }
    }

    // One message through its output, in the step. @return False when the output has sent its bound
    // for this step: the message waits for the next one.
    template <typename Message>
    bool send(Message& message, uint32_t& sent)
    {
        if (sent >= this->bound<Message>()) {
            return false;
        }
        ++sent;
        if constexpr (std::is_same_v<Message, sensor_msgs::PointCloud2>) {
            this->sendCloud(message);
        } else {
            this->output<Message>().send(message);
        }
        return true;
    }

    template <typename Message>
    uint32_t bound() const
    {
        const bool large = std::is_same_v<Message, sensor_msgs::PointCloud2> || std::is_same_v<Message, hesai_ros_driver::UdpFrame>;
        return large ? 1U : kSmallPerStep;
    }

    // hypha port: the points are copied once, from the message the callback made into the slot of the
    // output, in the step. A slot that is not free sends the message as it is.
    void sendCloud(sensor_msgs::PointCloud2& cloud)
    {
        std::vector<uint8_t> points;
        points.swap(cloud.data);
        const size_t bytes = points.size();
        // An output fails the step for a message above its bound: a cloud above cloud_max_bytes is left
        // out here, and the node runs on.
        const uint64_t encoded = ros::serialization::serializationLength(cloud) + bytes;
        if (encoded > this->cloud_max_bytes_) {
            HYPHA_LOG_WARN_THROTTLE(1.0, "points not sent: TooLarge ({} bytes, cloud_max_bytes is {})", encoded, this->cloud_max_bytes_);
            return;
        }
        this->points_.sendInPlace(cloud, bytes, [&points, bytes](hypha::Loan<sensor_msgs::PointCloud2>& loan) {
            std::memcpy(loan.data().data(), points.data(), bytes);
            return std::optional<size_t>(bytes);
        });
    }

    DriverParam          driver_param_;
    std::string          frame_id_;
    uint64_t             cloud_max_bytes_;
    std::chrono::seconds pcap_end_wait_;
    Handover             handover_;
    hypha::Bell          bell_;
    Output<sensor_msgs::PointCloud2>         points_;
    Output<sensor_msgs::Imu>                 imu_;
    Output<hesai_ros_driver::LossPacket>     packet_loss_;
    Output<hesai_ros_driver::Ptp>            ptp_;
    Output<std_msgs::UInt8MultiArray>        correction_;
    Output<hesai_ros_driver::UdpFrame>       packets_;
    Output<hesai_ros_driver::UdpPacket>      every_packet_;
    // The message that a step could not send because its output had sent its bound: the next step's first.
    std::optional<Handover::Item> held_;
    std::thread          worker_;
    std::atomic<bool>    waiting_for_the_lidar_{true};
    bool                 sdk_started_ = false;
    // Last: the SDK's threads call back into the members above until it is destroyed.
    HesaiLidarSdk<LidarPointXYZIRT> sdk_;
};

}  // namespace

int main(int argc, char** argv)
{
    return hypha::runNode<HesaiDriverNode>(argc, argv, "hesai_ros_driver_node");
}
