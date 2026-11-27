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

#include "livox_hap/driver_config.h"

#include <hypha/hypha.h>

#include <arpa/inet.h>

#include <format>

namespace livox_hap {

namespace {

/** The address as the SDK counts it: a lidar is known by its address as `s_addr` holds it. */
uint32_t IpStringToNum(const std::string& key, const std::string& ip_string) {
  in_addr address{};
  if (inet_pton(AF_INET, ip_string.c_str(), &address) != 1) {
    throw hypha::ParameterError("hypha: parameter '" + key + "': '" + ip_string + "' is no IPv4 address");
  }
  return address.s_addr;
}

}  // namespace

DriverConfig readDriverConfig() {
  const hypha::ConfigView node = hypha::config();
  const hypha::ConfigView lidar_net_info = hypha::config("lidar_net_info");
  const hypha::ConfigView host_net_info = hypha::config("host_net_info");
  const hypha::ConfigView lidar_config = hypha::config("lidar_config");
  const hypha::ConfigView extrinsic = hypha::config("lidar_config.extrinsic_parameter");

  DriverConfig config;
  config.publish_freq = node.optional<double>("publish_freq", 10.0, hypha::constraints::range(0.5, 100.0));
  config.frame_id = node.optional<std::string>("frame_id", "livox_frame");

  config.lidar_net_info = LidarNetInfo{
      .cmd_data_port = lidar_net_info.required<uint16_t>("cmd_data_port"),
      .push_msg_port = lidar_net_info.required<uint16_t>("push_msg_port"),
      .point_data_port = lidar_net_info.required<uint16_t>("point_data_port"),
      .imu_data_port = lidar_net_info.required<uint16_t>("imu_data_port"),
      .log_data_port = lidar_net_info.required<uint16_t>("log_data_port")};
  config.host_net_info = HostNetInfo{
      .cmd_data_ip = host_net_info.required<std::string>("cmd_data_ip", hypha::constraints::nonempty()),
      .cmd_data_port = host_net_info.required<uint16_t>("cmd_data_port"),
      .push_msg_port = host_net_info.required<uint16_t>("push_msg_port"),
      .point_data_port = host_net_info.required<uint16_t>("point_data_port"),
      .imu_data_port = host_net_info.required<uint16_t>("imu_data_port"),
      .log_data_port = host_net_info.required<uint16_t>("log_data_port")};
  IpStringToNum("host_net_info.cmd_data_ip", config.host_net_info.cmd_data_ip);

  config.lidar_config.handle = IpStringToNum(
      "lidar_config.ip", lidar_config.required<std::string>("ip", hypha::constraints::nonempty()));
  config.lidar_config.pcl_data_type = lidar_config.optional<int>("pcl_data_type", hypha::constraints::range(1, 2));
  config.lidar_config.pattern_mode = lidar_config.optional<int>("pattern_mode", hypha::constraints::range(0, 1));
  config.lidar_config.blind_spot_set = lidar_config.optional<int>("blind_spot_set", hypha::constraints::range(50, 200));
  config.lidar_config.extrinsic_param = ExtParameter{
      .roll = extrinsic.optional<float>("roll", 0.0F),
      .pitch = extrinsic.optional<float>("pitch", 0.0F),
      .yaw = extrinsic.optional<float>("yaw", 0.0F),
      .x = extrinsic.optional<int32_t>("x", 0),
      .y = extrinsic.optional<int32_t>("y", 0),
      .z = extrinsic.optional<int32_t>("z", 0)};
  return config;
}

std::string toSdkConfig(const DriverConfig& config) {
  const LidarNetInfo& lidar = config.lidar_net_info;
  const HostNetInfo& host = config.host_net_info;
  return std::format(
      R"({{
  "HAP": {{
    "lidar_net_info": {{
      "cmd_data_port": {},
      "push_msg_port": {},
      "point_data_port": {},
      "imu_data_port": {},
      "log_data_port": {}
    }},
    "host_net_info": {{
      "cmd_data_ip": "{}",
      "cmd_data_port": {},
      "push_msg_port": {},
      "point_data_port": {},
      "imu_data_port": {},
      "log_data_port": {}
    }}
  }}
}}
)",
      lidar.cmd_data_port, lidar.push_msg_port, lidar.point_data_port, lidar.imu_data_port,
      lidar.log_data_port, host.cmd_data_ip, host.cmd_data_port, host.push_msg_port,
      host.point_data_port, host.imu_data_port, host.log_data_port);
}

ExtParameter extrinsicOf(const LidarConfig& config) {
  ExtParameter param = config.extrinsic_param;
  if (config.pcl_data_type == kLivoxLidarCartesianCoordinateLowData) {
    // temporary resolution
    param.x = param.x / 10;
    param.y = param.y / 10;
    param.z = param.z / 10;
  }
  return param;
}

}  // namespace livox_hap
