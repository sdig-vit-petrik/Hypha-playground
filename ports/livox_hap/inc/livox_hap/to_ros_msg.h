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

// The messages of the driver: the frames and IMU samples of the lidar as Lddc of lddc.cpp
// made them.

#ifndef LIVOX_HAP_TO_ROS_MSG_H_
#define LIVOX_HAP_TO_ROS_MSG_H_

#include "livox_hap/lidar_pub_handler.h"

#include <livox_ros_driver2/CustomMsg.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>

#include <hypha/hypha.h>

#include <cstddef>
#include <span>

#include <string>

namespace livox_hap {

/** One point of the cloud: x, y, z, intensity, tag, line, timestamp, 26 bytes in all. */
#pragma pack(1)
typedef struct {
  float x;            /**< X axis, Unit:m */
  float y;            /**< Y axis, Unit:m */
  float z;            /**< Z axis, Unit:m */
  float reflectivity; /**< Reflectivity   */
  uint8_t tag;        /**< Livox point tag   */
  uint8_t line;       /**< Laser line id     */
  double timestamp;   /**< Timestamp of point*/
} LivoxPointXyzrtlt;
#pragma pack()

/** The largest message of a frame of @p points points, in serialized bytes: the points and room
 *  for the header, which is 7 field names and the frame id. */
constexpr uint64_t kMessageHeaderBytes = 1024;
constexpr uint64_t PointCloud2Bytes(uint64_t points) { return kMessageHeaderBytes + points * sizeof(LivoxPointXyzrtlt); }
constexpr uint64_t CustomMsgBytes(uint64_t points) { return kMessageHeaderBytes + points * 19; }

sensor_msgs::PointCloud2 ToPointCloud2(const PointFrame& frame, const std::string& frame_id);

/** hypha port: a cloud's fields; its points written into a cloud's data (width * point_step bytes);
 *  and both sent, in the step, straight into the slot of @p output (Output::sendInPlace): the points are
 *  written once. A slot the output cannot lend gets the same bytes in memory of its own. */
sensor_msgs::PointCloud2 PointCloud2Head(const PointFrame& frame, const std::string& frame_id);
void WritePointCloud2Points(const PointFrame& frame, std::span<std::byte> data);
void SendPointCloud2(hypha::Output<sensor_msgs::PointCloud2>& output, const PointFrame& frame, const std::string& frame_id);

livox_ros_driver2::CustomMsg ToCustomMsg(const PointFrame& frame, uint32_t handle,
                                         const std::string& frame_id);

sensor_msgs::Imu ToImuMsg(const ImuData& imu_data, const std::string& frame_id);

}  // namespace livox_hap

#endif  // LIVOX_HAP_TO_ROS_MSG_H_
