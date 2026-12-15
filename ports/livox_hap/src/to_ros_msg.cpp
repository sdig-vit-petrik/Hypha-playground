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

#include "livox_hap/to_ros_msg.h"

#include <hypha/hypha.h>

#include <cstring>
#include <optional>

namespace livox_hap {

using PointField = sensor_msgs::PointField;

namespace {

void InitPointcloud2MsgHeader(sensor_msgs::PointCloud2& cloud, const std::string& frame_id) {
  cloud.header.frame_id.assign(frame_id);
  cloud.height = 1;
  cloud.width = 0;
  cloud.fields.resize(7);
  cloud.fields[0].offset = 0;
  cloud.fields[0].name = "x";
  cloud.fields[0].count = 1;
  cloud.fields[0].datatype = PointField::FLOAT32;
  cloud.fields[1].offset = 4;
  cloud.fields[1].name = "y";
  cloud.fields[1].count = 1;
  cloud.fields[1].datatype = PointField::FLOAT32;
  cloud.fields[2].offset = 8;
  cloud.fields[2].name = "z";
  cloud.fields[2].count = 1;
  cloud.fields[2].datatype = PointField::FLOAT32;
  cloud.fields[3].offset = 12;
  cloud.fields[3].name = "intensity";
  cloud.fields[3].count = 1;
  cloud.fields[3].datatype = PointField::FLOAT32;
  cloud.fields[4].offset = 16;
  cloud.fields[4].name = "tag";
  cloud.fields[4].count = 1;
  cloud.fields[4].datatype = PointField::UINT8;
  cloud.fields[5].offset = 17;
  cloud.fields[5].name = "line";
  cloud.fields[5].count = 1;
  cloud.fields[5].datatype = PointField::UINT8;
  cloud.fields[6].offset = 18;
  cloud.fields[6].name = "timestamp";
  cloud.fields[6].count = 1;
  cloud.fields[6].datatype = PointField::FLOAT64;
  cloud.point_step = sizeof(LivoxPointXyzrtlt);
}

hypha_msgs::RosTime ToRosStamp(uint64_t timestamp) {
  return hypha::toRosTime(hypha::Time::fromNanos(static_cast<int64_t>(timestamp)));
}

}  // namespace

// hypha port: the cloud's fields (PointCloud2Head) and its points (WritePointCloud2Points) apart, so
// that the points are written once, into the slot of the output (SendPointCloud2).
sensor_msgs::PointCloud2 PointCloud2Head(const PointFrame& frame, const std::string& frame_id) {
  sensor_msgs::PointCloud2 cloud;
  InitPointcloud2MsgHeader(cloud, frame_id);

  cloud.point_step = sizeof(LivoxPointXyzrtlt);

  cloud.width = frame.points.size();
  cloud.row_step = cloud.width * cloud.point_step;

  cloud.is_bigendian = false;
  cloud.is_dense     = true;

  cloud.header.stamp = ToRosStamp(frame.base_time);
  return cloud;
}

void WritePointCloud2Points(const PointFrame& frame, std::span<std::byte> data) {
  for (size_t i = 0; i < frame.points.size(); ++i) {
    LivoxPointXyzrtlt point;
    point.x = frame.points[i].x;
    point.y = frame.points[i].y;
    point.z = frame.points[i].z;
    point.reflectivity = frame.points[i].intensity;
    point.tag = frame.points[i].tag;
    point.line = frame.points[i].line;
    point.timestamp = static_cast<double>(frame.points[i].offset_time);
    memcpy(&data[i * sizeof(LivoxPointXyzrtlt)], &point, sizeof(LivoxPointXyzrtlt));
  }
}

sensor_msgs::PointCloud2 ToPointCloud2(const PointFrame& frame, const std::string& frame_id) {
  sensor_msgs::PointCloud2 cloud = PointCloud2Head(frame, frame_id);
  cloud.data.resize(frame.points.size() * sizeof(LivoxPointXyzrtlt));
  WritePointCloud2Points(frame, std::as_writable_bytes(std::span(cloud.data)));
  return cloud;
}

void SendPointCloud2(hypha::Output<sensor_msgs::PointCloud2>& output, const PointFrame& frame, const std::string& frame_id) {
  const size_t bytes = frame.points.size() * sizeof(LivoxPointXyzrtlt);
  output.sendInPlace(PointCloud2Head(frame, frame_id), bytes, [&frame, bytes](hypha::Loan<sensor_msgs::PointCloud2>& loan) {
    WritePointCloud2Points(frame, loan.data());
    return std::optional<size_t>(bytes);
  });
}

livox_ros_driver2::CustomMsg ToCustomMsg(const PointFrame& frame, uint32_t handle,
                                         const std::string& frame_id) {
  livox_ros_driver2::CustomMsg livox_msg;
  livox_msg.header.frame_id.assign(frame_id);

  livox_msg.timebase = frame.base_time;

  livox_msg.header.stamp = ToRosStamp(frame.base_time);

  livox_msg.point_num = frame.points.size();
  livox_msg.lidar_id = handle;

  livox_msg.points.reserve(frame.points.size());
  for (const PointXyzlt& source : frame.points) {
    livox_ros_driver2::CustomPoint point;
    point.x = source.x;
    point.y = source.y;
    point.z = source.z;
    point.reflectivity = source.intensity;
    point.tag = source.tag;
    point.line = source.line;
    point.offset_time = static_cast<uint32_t>(source.offset_time - frame.base_time);

    livox_msg.points.push_back(std::move(point));
  }
  return livox_msg;
}

sensor_msgs::Imu ToImuMsg(const ImuData& imu_data, const std::string& frame_id) {
  sensor_msgs::Imu imu_msg;
  imu_msg.header.frame_id = frame_id;

  imu_msg.header.stamp = ToRosStamp(imu_data.time_stamp);  // to ros time stamp

  imu_msg.angular_velocity.x = imu_data.gyro_x;
  imu_msg.angular_velocity.y = imu_data.gyro_y;
  imu_msg.angular_velocity.z = imu_data.gyro_z;
  imu_msg.linear_acceleration.x = imu_data.acc_x;
  imu_msg.linear_acceleration.y = imu_data.acc_y;
  imu_msg.linear_acceleration.z = imu_data.acc_z;
  return imu_msg;
}

}  // namespace livox_hap
