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
 * File: to_ros_msg.cpp
 * Description: The conversions of the vendor SDK's data into messages, from
 *              source_driver_ros1.hpp (Source Driver for ROS1) of HesaiLidar_ROS_2.0
 */

#include "hesai_lidar/to_ros_msg.h"

#include <hypha/hypha.h>

#include <cstddef>
#include <cstring>
#include <limits>
#include <span>

HYPHA_LOG_MODULE_INIT("hesai_ros_driver_node")

using namespace hesai::lidar;

namespace {

// The six fields of a point of the cloud, one after the other, as the message lays them out.
#pragma pack(push, 1)
struct CloudPoint
{
  float x;
  float y;
  float z;
  float intensity;
  uint16_t ring;
  double timestamp;
};
#pragma pack(pop)

static_assert(sizeof(CloudPoint) == 26);

}  // namespace

namespace hesai_lidar {

// hypha port: the cloud's fields (CloudHead) and its points (WriteCloudPoints) apart, so that the
// points are written once, into the slot of the publisher (PublishRosMsg).
sensor_msgs::PointCloud2 CloudHead(const LidarDecodedFrame<LidarPointXYZIRT>& frame, const std::string& frame_id)
{
  sensor_msgs::PointCloud2 ros_msg;
  uint32_t points_number = (frame.fParam.IsMultiFrameFrequency() == 0) ? frame.points_num : frame.multi_points_num;
  uint32_t packet_number = (frame.fParam.IsMultiFrameFrequency() == 0) ? frame.packet_num : frame.multi_packet_num;
  int frame_index = (frame.fParam.IsMultiFrameFrequency() == 0) ? frame.frame_index : frame.multi_frame_index;
  double frame_start_timestamp = (frame.fParam.IsMultiFrameFrequency() == 0) ? frame.frame_start_timestamp : frame.multi_frame_start_timestamp;
  double frame_end_timestamp = (frame.fParam.IsMultiFrameFrequency() == 0) ? frame.frame_end_timestamp : frame.multi_frame_end_timestamp;
  const char *prefix = (frame.fParam.IsMultiFrameFrequency() == 0) ? "raw" : "multi";
  ros_msg.width = points_number;
  ros_msg.height = 1; 

  ros_msg.fields = {
    {.name = "x", .offset = offsetof(CloudPoint, x), .datatype = sensor_msgs::PointField::FLOAT32, .count = 1},
    {.name = "y", .offset = offsetof(CloudPoint, y), .datatype = sensor_msgs::PointField::FLOAT32, .count = 1},
    {.name = "z", .offset = offsetof(CloudPoint, z), .datatype = sensor_msgs::PointField::FLOAT32, .count = 1},
    {.name = "intensity", .offset = offsetof(CloudPoint, intensity), .datatype = sensor_msgs::PointField::FLOAT32, .count = 1},
    {.name = "ring", .offset = offsetof(CloudPoint, ring), .datatype = sensor_msgs::PointField::UINT16, .count = 1},
    {.name = "timestamp", .offset = offsetof(CloudPoint, timestamp), .datatype = sensor_msgs::PointField::FLOAT64, .count = 1},
  };

  ros_msg.point_step = sizeof(CloudPoint);
  ros_msg.row_step = ros_msg.width * ros_msg.point_step;
  ros_msg.is_dense = false;
  HYPHA_LOG_INFO("{} frame:{} points:{} packet:{} start time:{:f} end time:{:f}", prefix, frame_index, points_number, packet_number, frame_start_timestamp, frame_end_timestamp);
  int64_t sec = static_cast<int64_t>(frame_start_timestamp);  
  if (sec <= std::numeric_limits<int32_t>::max()) {
    ros_msg.header.stamp = hypha::toRosTime(hypha::Time::fromSeconds(frame_start_timestamp));
  } else {
    HYPHA_LOG_WARN("ros1 does not support timestamps greater than 19 January 2038 03:14:07 (now {:f})", frame_start_timestamp);
  }
  ros_msg.header.frame_id = frame_id;
  return ros_msg;
}

void WriteCloudPoints(const LidarDecodedFrame<LidarPointXYZIRT>& frame, std::span<std::byte> data)
{
  uint32_t points_number = (frame.fParam.IsMultiFrameFrequency() == 0) ? frame.points_num : frame.multi_points_num;
  LidarPointXYZIRT *pPoints = (frame.fParam.IsMultiFrameFrequency() == 0) ? frame.points : frame.multi_points;
  for (size_t i = 0; i < points_number; i++)
  {
    LidarPointXYZIRT point = pPoints[i];
    CloudPoint ros_point;
    ros_point.x = point.x;
    ros_point.y = point.y;
    ros_point.z = point.z;
    ros_point.intensity = point.intensity;
    ros_point.ring = point.ring;
    ros_point.timestamp = point.timestamp;
    std::memcpy(&data[i * sizeof(CloudPoint)], &ros_point, sizeof(CloudPoint));
  }
}

sensor_msgs::PointCloud2 ToRosMsg(const LidarDecodedFrame<LidarPointXYZIRT>& frame, const std::string& frame_id)
{
  sensor_msgs::PointCloud2 ros_msg = CloudHead(frame, frame_id);
  ros_msg.data.resize(ros_msg.width * ros_msg.point_step);
  WriteCloudPoints(frame, std::as_writable_bytes(std::span(ros_msg.data)));
  return ros_msg;
}

bool PublishRosMsg(hypha::Publisher<sensor_msgs::PointCloud2>& publisher,
                   const LidarDecodedFrame<LidarPointXYZIRT>& frame, const std::string& frame_id)
{
  sensor_msgs::PointCloud2 head = CloudHead(frame, frame_id);
  const size_t bytes = static_cast<size_t>(head.width) * head.point_step;
  auto loan = publisher.loan(std::move(head), bytes);
  if (!loan) {
    return false;
  }
  WriteCloudPoints(frame, loan->data());
  if (!publisher.publish(std::move(*loan))) {
    HYPHA_LOG_WARN_THROTTLE(1.0, "{} not sent: {}", publisher.topic(), publisher.lastPublishStatus().name());
  }
  return true;
}

hesai_ros_driver::UdpPacket ToRosMsg(const UdpPacket& ros_msg, double timestamp) {
  hesai_ros_driver::UdpPacket rawpacket;
  rawpacket.size = ros_msg.packet_len;
  rawpacket.data.resize(ros_msg.packet_len);
  memcpy(&rawpacket.data[0], &ros_msg.buffer[0], ros_msg.packet_len);
  rawpacket.stamp = hypha::toRosTime(hypha::Time::fromSeconds(timestamp));
  return rawpacket;
}

hesai_ros_driver::UdpFrame ToRosMsg(const UdpFrame_t& ros_msg, double timestamp, const std::string& frame_id) {
  hesai_ros_driver::UdpFrame rs_msg;
  for (size_t i = 0 ; i < ros_msg.size(); i++) {
    hesai_ros_driver::UdpPacket rawpacket;
    rawpacket.size = ros_msg[i].packet_len;
    rawpacket.data.resize(ros_msg[i].packet_len);
    memcpy(&rawpacket.data[0], &ros_msg[i].buffer[0], ros_msg[i].packet_len);
    rs_msg.packets.push_back(rawpacket);
  }
  int64_t sec = static_cast<int64_t>(timestamp);  
  if (sec <= std::numeric_limits<int32_t>::max()) {
    rs_msg.header.stamp = hypha::toRosTime(hypha::Time::fromSeconds(timestamp));
  } else {
    HYPHA_LOG_WARN("ros1 does not support timestamps greater than 19 January 2038 03:14:07 (now {:f})", timestamp);
  }
  rs_msg.header.frame_id = frame_id;
  return rs_msg;
}

std_msgs::UInt8MultiArray ToRosMsg(const u8Array_t& correction_string) {
  std_msgs::UInt8MultiArray msg;
  msg.data.resize(correction_string.size());
  std::copy(correction_string.begin(), correction_string.end(), msg.data.begin());
  return msg;
}

hesai_ros_driver::LossPacket ToRosMsg(const uint32_t& total_packet_count, const uint32_t& total_packet_loss_count)
{
  hesai_ros_driver::LossPacket msg;
  msg.total_packet_count = total_packet_count;
  msg.total_packet_loss_count = total_packet_loss_count;  
  return msg;
}

hesai_ros_driver::Ptp ToRosMsg(const uint8_t& ptp_lock_offset, const u8Array_t& ptp_status)
{
  hesai_ros_driver::Ptp msg;
  msg.ptp_lock_offset = ptp_lock_offset;
  msg.ptp_status_size = ptp_status.size();
  msg.ptp_status.resize(ptp_status.size());
  std::copy(ptp_status.begin(), ptp_status.end(), msg.ptp_status.begin());
  return msg;
}

sensor_msgs::Imu ToRosMsg(const LidarImuData &imu_config_, const std::string& frame_id)
{
  sensor_msgs::Imu ros_msg;
  int64_t sec = static_cast<int64_t>(imu_config_.timestamp);  
  if (sec <= std::numeric_limits<int32_t>::max()) {
    ros_msg.header.stamp = hypha::toRosTime(hypha::Time::fromSeconds(imu_config_.timestamp));
  } else {
    HYPHA_LOG_WARN("ros1 does not support timestamps greater than 19 January 2038 03:14:07 (now {:f})", imu_config_.timestamp);
  }
  ros_msg.header.frame_id = frame_id;
  ros_msg.linear_acceleration.x = (imu_config_.imu_accel_x);
  ros_msg.linear_acceleration.y = (imu_config_.imu_accel_y);
  ros_msg.linear_acceleration.z = (imu_config_.imu_accel_z);
  ros_msg.angular_velocity.x = (imu_config_.imu_ang_vel_x);
  ros_msg.angular_velocity.y = (imu_config_.imu_ang_vel_y);
  ros_msg.angular_velocity.z = (imu_config_.imu_ang_vel_z);
  return ros_msg;
}

}  // namespace hesai_lidar
