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

#include "livox_hap/lidar_pub_handler.h"
#include <hypha_log/hypha_log.h>

#include <cmath>
#include <cstring>
#include <numbers>

HYPHA_LOG_MODULE_INIT("livox_lidar_publisher")

namespace livox_hap {

const double PI = std::numbers::pi;

namespace {

/** The bytes of a packet before its data: the packet ends in the one byte of its data[1]. */
const uint32_t kPacketHeaderLength = sizeof(LivoxLidarEthernetPacket) - 1;

/** True when the packet holds the data of all its points. */
template <typename RawPoint>
bool HoldsAllPoints(const RawPacket& pkt) {
  const bool holds = pkt.raw_data.size() >= pkt.point_num * sizeof(RawPoint);
  if (!holds) {
    HYPHA_LOG_WARN_THROTTLE(1.0, "packet of {} points holds {} bytes: dropped", pkt.point_num, pkt.raw_data.size());
  }
  return holds;
}

uint64_t GetEthPacketTimestamp(uint8_t timestamp_type, const uint8_t* time_stamp, uint8_t size) {
  uint64_t stamp = 0;
  memcpy(&stamp, time_stamp, size);

  if (timestamp_type == kTimestampTypeGptpOrPtp ||
      timestamp_type == kTimestampTypeGps) {
    return stamp;
  }

  return hypha::now().nanos();
}

}  // namespace

std::optional<ImuData> ToImuData(const LivoxLidarEthernetPacket& packet) {
  if (packet.length < kPacketHeaderLength + sizeof(LivoxLidarImuRawPoint)) {
    return std::nullopt;
  }
  const LivoxLidarImuRawPoint* imu = reinterpret_cast<const LivoxLidarImuRawPoint*>(packet.data);
  ImuData imu_data;
  imu_data.time_stamp = GetEthPacketTimestamp(packet.time_type,
                                              packet.timestamp, sizeof(packet.timestamp));
  imu_data.gyro_x = imu->gyro_x;
  imu_data.gyro_y = imu->gyro_y;
  imu_data.gyro_z = imu->gyro_z;
  imu_data.acc_x = imu->acc_x;
  imu_data.acc_y = imu->acc_y;
  imu_data.acc_z = imu->acc_z;
  return imu_data;
}

std::optional<RawPacket> ToRawPacket(const LivoxLidarEthernetPacket& data) {
  if (data.length < kPacketHeaderLength || data.dot_num == 0) {
    return std::nullopt;
  }
  RawPacket packet = {};
  packet.timestamp_sync = data.time_type != kTimestampTypeNoSync;
  packet.data_type = data.data_type;
  packet.point_num = data.dot_num;
  packet.point_interval = data.time_interval * 100 / data.dot_num;  //ns
  packet.time_stamp = GetEthPacketTimestamp(data.time_type,
                                            data.timestamp, sizeof(data.timestamp));
  uint32_t length = data.length - kPacketHeaderLength;
  packet.raw_data.insert(packet.raw_data.end(), data.data, data.data + length);
  return packet;
}

/*******************************/
/*  LidarPubHandler Definitions*/
LidarPubHandler::LidarPubHandler(const ExtParameter& extrinsic_param, const double publish_freq) {
  publish_interval_ = (kNsPerSecond / (publish_freq * 10)) * 10;
  publish_interval_tolerance_ = publish_interval_ - kNsTolerantFrameTimeDeviation;
  publish_interval_ms_ = publish_interval_ / kRatioOfMsToNs;

  extrinsic_.trans[0] = extrinsic_param.x;
  extrinsic_.trans[1] = extrinsic_param.y;
  extrinsic_.trans[2] = extrinsic_param.z;

  double cos_roll = cos(static_cast<double>(extrinsic_param.roll * PI / 180.0));
  double cos_pitch = cos(static_cast<double>(extrinsic_param.pitch * PI / 180.0));
  double cos_yaw = cos(static_cast<double>(extrinsic_param.yaw * PI / 180.0));
  double sin_roll = sin(static_cast<double>(extrinsic_param.roll * PI / 180.0));
  double sin_pitch = sin(static_cast<double>(extrinsic_param.pitch * PI / 180.0));
  double sin_yaw = sin(static_cast<double>(extrinsic_param.yaw * PI / 180.0));

  extrinsic_.rotation[0][0] = cos_pitch * cos_yaw;
  extrinsic_.rotation[0][1] = sin_roll * sin_pitch * cos_yaw - cos_roll * sin_yaw;
  extrinsic_.rotation[0][2] = cos_roll * sin_pitch * cos_yaw + sin_roll * sin_yaw;

  extrinsic_.rotation[1][0] = cos_pitch * sin_yaw;
  extrinsic_.rotation[1][1] = sin_roll * sin_pitch * sin_yaw + cos_roll * cos_yaw;
  extrinsic_.rotation[1][2] = cos_roll * sin_pitch * sin_yaw - sin_roll * cos_yaw;

  extrinsic_.rotation[2][0] = -sin_pitch;
  extrinsic_.rotation[2][1] = sin_roll * cos_pitch;
  extrinsic_.rotation[2][2] = cos_roll * cos_pitch;
}

uint64_t LidarPubHandler::GetLidarBaseTime() {
  if (points_clouds_.empty()) {
    return 0;
  }
  return points_clouds_.at(0).offset_time;
}

std::optional<PointFrame> LidarPubHandler::GetLidarPointClouds() {
  PointFrame frame;
  frame.base_time = GetLidarBaseTime();
  frame.points.swap(points_clouds_);
  if (frame.points.empty()) {
    return std::nullopt;
  }
  return frame;
}

uint64_t LidarPubHandler::GetRecentTimeStamp() {
  if (points_clouds_.empty()) {
    return 0;
  }
  return points_clouds_.back().offset_time;
}

std::optional<PointFrame> LidarPubHandler::CheckTimer() {
  if (timestamp_sync_) { // Enable time synchronization
    uint64_t recent_time_ms = GetRecentTimeStamp() / kRatioOfMsToNs;
    if ((recent_time_ms % publish_interval_ms_ != 0) || recent_time_ms == 0) {
      return std::nullopt;
    }

    uint64_t diff = GetRecentTimeStamp() - GetLidarBaseTime();
    if (diff < publish_interval_tolerance_) {
      return std::nullopt;
    }

    return GetLidarPointClouds();
  } else { // Disable time synchronization
    auto now_time = hypha::steadyNow();
    //First Set
    if (first_) {
      last_pub_time_ = now_time;
      first_ = false;
      return std::nullopt;
    }
    if (now_time - last_pub_time_ < hypha::Duration::fromNanos(publish_interval_)) {
      return std::nullopt;
    }
    last_pub_time_ += hypha::Duration::fromNanos(publish_interval_);
    return GetLidarPointClouds();
  }
}

//convert to standard format and extrinsic compensate
void LidarPubHandler::PointCloudProcess(const RawPacket& pkt) {
  timestamp_sync_ = pkt.timestamp_sync;
  LivoxLidarPointCloudProcess(pkt);
}

void LidarPubHandler::LivoxLidarPointCloudProcess(const RawPacket& pkt) {
  switch (pkt.data_type) {
    case kLivoxLidarCartesianCoordinateHighData:
      ProcessCartesianHighPoint(pkt);
      break;
    case kLivoxLidarCartesianCoordinateLowData:
      ProcessCartesianLowPoint(pkt);
      break;
    default:
      HYPHA_LOG_WARN_THROTTLE(1.0, "unknown data type: {} !!", static_cast<int>(pkt.data_type));
      break;
  }
}

void LidarPubHandler::ProcessCartesianHighPoint(const RawPacket& pkt) {
  if (!HoldsAllPoints<LivoxLidarCartesianHighRawPoint>(pkt)) {
    return;
  }
  const LivoxLidarCartesianHighRawPoint* raw = reinterpret_cast<const LivoxLidarCartesianHighRawPoint*>(pkt.raw_data.data());
  PointXyzlt point = {};
  for (uint32_t i = 0; i < pkt.point_num; i++) {
    point.x = (raw[i].x * extrinsic_.rotation[0][0] +
              raw[i].y * extrinsic_.rotation[0][1] +
              raw[i].z * extrinsic_.rotation[0][2] + extrinsic_.trans[0]) / 1000.0;
    point.y = (raw[i].x* extrinsic_.rotation[1][0] +
              raw[i].y * extrinsic_.rotation[1][1] +
              raw[i].z * extrinsic_.rotation[1][2] + extrinsic_.trans[1]) / 1000.0;
    point.z = (raw[i].x * extrinsic_.rotation[2][0] +
              raw[i].y * extrinsic_.rotation[2][1] +
              raw[i].z * extrinsic_.rotation[2][2] + extrinsic_.trans[2]) / 1000.0;
    point.intensity = raw[i].reflectivity;
    point.line = i % kLineNumberHAP;
    point.tag = raw[i].tag;
    point.offset_time = pkt.time_stamp + i * pkt.point_interval;
    points_clouds_.push_back(point);
  }
}

void LidarPubHandler::ProcessCartesianLowPoint(const RawPacket& pkt) {
  if (!HoldsAllPoints<LivoxLidarCartesianLowRawPoint>(pkt)) {
    return;
  }
  const LivoxLidarCartesianLowRawPoint* raw = reinterpret_cast<const LivoxLidarCartesianLowRawPoint*>(pkt.raw_data.data());
  PointXyzlt point = {};
  for (uint32_t i = 0; i < pkt.point_num; i++) {
    point.x = (raw[i].x * extrinsic_.rotation[0][0] +
              raw[i].y * extrinsic_.rotation[0][1] +
              raw[i].z * extrinsic_.rotation[0][2] + extrinsic_.trans[0]) / 100.0;
    point.y = (raw[i].x* extrinsic_.rotation[1][0] +
              raw[i].y * extrinsic_.rotation[1][1] +
              raw[i].z * extrinsic_.rotation[1][2] + extrinsic_.trans[1]) / 100.0;
    point.z = (raw[i].x * extrinsic_.rotation[2][0] +
              raw[i].y * extrinsic_.rotation[2][1] +
              raw[i].z * extrinsic_.rotation[2][2] + extrinsic_.trans[2]) / 100.0;
    point.intensity = raw[i].reflectivity;
    point.line = i % kLineNumberHAP;
    point.tag = raw[i].tag;
    point.offset_time = pkt.time_stamp + i * pkt.point_interval;
    points_clouds_.push_back(point);
  }
}

}  // namespace livox_hap
