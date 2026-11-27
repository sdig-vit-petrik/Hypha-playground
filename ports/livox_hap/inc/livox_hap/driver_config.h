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

#pragma once

// The configuration of the driver: the launch file's parameters and the JSON file of the HAP
// (config/HAP_config.json), as one parameter file. See config/livox_hap.toml.

#include "livox_hap/lidar_pub_handler.h"

#include <cstdint>
#include <optional>
#include <string>

namespace livox_hap {

/** The lidar's ports, `HAP.lidar_net_info` of the JSON file. */
struct LidarNetInfo
{
    uint16_t cmd_data_port;
    uint16_t push_msg_port;
    uint16_t point_data_port;
    uint16_t imu_data_port;
    uint16_t log_data_port;
};

/** The host's address and ports, `HAP.host_net_info` of the JSON file. */
struct HostNetInfo
{
    std::string cmd_data_ip;
    uint16_t    cmd_data_port;
    uint16_t    push_msg_port;
    uint16_t    point_data_port;
    uint16_t    imu_data_port;
    uint16_t    log_data_port;
};

/** One entry of `lidar_configs` of the JSON file; a setting left out is not sent to the lidar. */
struct LidarConfig
{
    uint32_t                 handle;
    std::optional<int>       pcl_data_type;
    std::optional<int>       pattern_mode;
    std::optional<int>       blind_spot_set;
    ExtParameter             extrinsic_param;
};

struct DriverConfig
{
    double       publish_freq;
    std::string  frame_id;
    LidarNetInfo lidar_net_info;
    HostNetInfo  host_net_info;
    LidarConfig  lidar_config;
};

/** Reads the parameter file of the node. @throws hypha::ParameterError for a value it refuses. */
DriverConfig readDriverConfig();

/** The JSON text of the SDK's configuration file, which is all the SDK reads its network from. */
std::string toSdkConfig(const DriverConfig& config);

/** The extrinsic the points are transformed by: the configured one, in the unit of their data. */
ExtParameter extrinsicOf(const LidarConfig& config);

}  // namespace livox_hap
