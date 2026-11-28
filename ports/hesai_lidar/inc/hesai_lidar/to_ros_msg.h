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
 * File: to_ros_msg.h
 * Description: The conversions of the vendor SDK's data into messages, from
 *              source_driver_ros1.hpp (Source Driver for ROS1) of HesaiLidar_ROS_2.0
 */

#pragma once
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <std_msgs/UInt8MultiArray.h>
#include "hesai_ros_driver/LossPacket.h"
#include "hesai_ros_driver/Ptp.h"
#include "hesai_ros_driver/UdpFrame.h"
#include "hesai_ros_driver/UdpPacket.h"
#include "lidar_types.h"

#include <hypha/hypha.h>

#include <cstddef>
#include <span>
#include <string>

namespace hesai_lidar {

// Convert point clouds into messages
sensor_msgs::PointCloud2 ToRosMsg(const hesai::lidar::LidarDecodedFrame<hesai::lidar::LidarPointXYZIRT>& frame, const std::string& frame_id);
// hypha port: a cloud's fields, its points written into a cloud's data (width * point_step bytes),
// and both straight into a loan of @p publisher, sent; false when it lends none (nothing sent).
sensor_msgs::PointCloud2 CloudHead(const hesai::lidar::LidarDecodedFrame<hesai::lidar::LidarPointXYZIRT>& frame, const std::string& frame_id);
void WriteCloudPoints(const hesai::lidar::LidarDecodedFrame<hesai::lidar::LidarPointXYZIRT>& frame, std::span<std::byte> data);
bool PublishRosMsg(hypha::Publisher<sensor_msgs::PointCloud2>& publisher,
                   const hesai::lidar::LidarDecodedFrame<hesai::lidar::LidarPointXYZIRT>& frame, const std::string& frame_id);
// Convert packets into messages
hesai_ros_driver::UdpFrame ToRosMsg(const hesai::lidar::UdpFrame_t& ros_msg, double timestamp, const std::string& frame_id);
hesai_ros_driver::UdpPacket ToRosMsg(const hesai::lidar::UdpPacket& ros_msg, double timestamp);
// Convert correction string into messages
std_msgs::UInt8MultiArray ToRosMsg(const hesai::lidar::u8Array_t& correction_string);
// Convert packet loss condition into messages
hesai_ros_driver::LossPacket ToRosMsg(const uint32_t& total_packet_count, const uint32_t& total_packet_loss_count);
// Convert ptp lock offset, status into messages
hesai_ros_driver::Ptp ToRosMsg(const uint8_t& ptp_lock_offset, const hesai::lidar::u8Array_t& ptp_status);
// Convert imu into messages
sensor_msgs::Imu ToRosMsg(const hesai::lidar::LidarImuData& imu_config_, const std::string& frame_id);

}  // namespace hesai_lidar
