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

// The packets of the HAP into points, and the points into frames: LidarPubHandler and the
// packet callback of pub_handler.cpp, with the types of comm.h that they use.

#ifndef LIVOX_HAP_LIDAR_PUB_HANDLER_H_
#define LIVOX_HAP_LIDAR_PUB_HANDLER_H_

#include <hypha/hypha.h>

#include <livox_lidar_def.h>

#include <cstdint>
#include <optional>
#include <vector>

namespace livox_hap {

const uint64_t kNsPerSecond = 1000000000;
const uint32_t kNsTolerantFrameTimeDeviation = 1000000; /**< 1ms  = 1000000ns */
const uint32_t kRatioOfMsToNs = 1000000; /**< 1ms  = 1000000ns */

/** Device Line Number **/
const uint8_t kLineNumberHAP = 6;

/** Timestamp sync mode define. */
typedef enum {
  kTimestampTypeNoSync = 0, /**< No sync signal mode. */
  kTimestampTypeGptpOrPtp = 1,    /**< gPTP or PTP sync mode */
  kTimestampTypeGps = 2   /**< GPS sync mode. */
} TimestampType;

#pragma pack(1)

typedef struct {
  float x;
  float y;
  float z;
  float intensity;
  uint8_t tag;
  uint8_t line;
  uint64_t offset_time;
} PointXyzlt;

#pragma pack()

typedef struct {
  float roll;  /**< Roll angle, unit: degree. */
  float pitch; /**< Pitch angle, unit: degree. */
  float yaw;   /**< Yaw angle, unit: degree. */
  int32_t x;   /**< X translation, unit: mm. */
  int32_t y;   /**< Y translation, unit: mm. */
  int32_t z;   /**< Z translation, unit: mm. */
} ExtParameter;

typedef float TranslationVector[3]; /**< x, y, z translation, unit: mm. */
typedef float RotationMatrix[3][3];

typedef struct {
  TranslationVector trans;
  RotationMatrix rotation;
} ExtParameterDetailed;

/** One point data packet of the lidar, copied from the SDK's callback. */
typedef struct {
  bool timestamp_sync;
  uint32_t point_num;
  uint8_t data_type;
  uint64_t time_stamp;
  uint64_t point_interval;
  std::vector<uint8_t> raw_data;
} RawPacket;

typedef struct {
  uint64_t time_stamp;
  float gyro_x;        /**< Gyroscope X axis, Unit:rad/s */
  float gyro_y;        /**< Gyroscope Y axis, Unit:rad/s */
  float gyro_z;        /**< Gyroscope Z axis, Unit:rad/s */
  float acc_x;         /**< Accelerometer X axis, Unit:g */
  float acc_y;         /**< Accelerometer Y axis, Unit:g */
  float acc_z;         /**< Accelerometer Z axis, Unit:g */
} ImuData;

/** The points of one publish period, in the order they were received. */
typedef struct {
  uint64_t base_time;
  std::vector<PointXyzlt> points;
} PointFrame;

/** The IMU packet of the lidar as the callback of pub_handler.cpp read it; empty when too short. */
std::optional<ImuData> ToImuData(const LivoxLidarEthernetPacket& packet);

/** The point packet of the lidar as the callback of pub_handler.cpp read it; empty when it has
 *  no point or no room for its header. */
std::optional<RawPacket> ToRawPacket(const LivoxLidarEthernetPacket& packet);

class LidarPubHandler {
 public:
  LidarPubHandler(const ExtParameter& extrinsic_param, const double publish_freq);

  /** Converts a packet to standard format and extrinsic compensates it. */
  void PointCloudProcess(const RawPacket& pkt);

  /** The points of the period that the packets processed so far have completed, if one has. */
  std::optional<PointFrame> CheckTimer();

 private:
  void LivoxLidarPointCloudProcess(const RawPacket& pkt);
  void ProcessCartesianHighPoint(const RawPacket& pkt);
  void ProcessCartesianLowPoint(const RawPacket& pkt);
  std::optional<PointFrame> GetLidarPointClouds();
  uint64_t GetRecentTimeStamp();
  uint64_t GetLidarBaseTime();

  std::vector<PointXyzlt> points_clouds_;
  ExtParameterDetailed extrinsic_;

  //pub config
  uint64_t publish_interval_;
  uint64_t publish_interval_tolerance_;
  uint64_t publish_interval_ms_;
  bool timestamp_sync_ = false;
  bool first_ = true;
  hypha::SteadyTime last_pub_time_;
};

}  // namespace livox_hap

#endif  // LIVOX_HAP_LIDAR_PUB_HANDLER_H_
