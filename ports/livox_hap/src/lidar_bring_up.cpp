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

#include "livox_hap/lidar_bring_up.h"

#include <hypha/hypha.h>

#include <arpa/inet.h>

#include <chrono>
#include <thread>

HYPHA_LOG_MODULE_INIT("livox_lidar_publisher")

namespace livox_hap {

namespace {

std::string IpNumToString(uint32_t ip_num) {
  in_addr ip{};
  ip.s_addr = ip_num;
  char text[INET_ADDRSTRLEN] = {};
  inet_ntop(AF_INET, &ip, text, sizeof(text));
  return text;
}

livox_status SendDataType(const LidarConfig& config, LivoxLidarAsyncControlCallback cb, void* client_data) {
  return SetLivoxLidarPclDataType(config.handle, static_cast<LivoxLidarPointDataType>(*config.pcl_data_type),
                                  cb, client_data);
}

livox_status SendScanPattern(const LidarConfig& config, LivoxLidarAsyncControlCallback cb, void* client_data) {
  return SetLivoxLidarScanPattern(config.handle, static_cast<LivoxLidarScanPattern>(*config.pattern_mode),
                                  cb, client_data);
}

livox_status SendBlindSpot(const LidarConfig& config, LivoxLidarAsyncControlCallback cb, void* client_data) {
  return SetLivoxLidarBlindSpot(config.handle, *config.blind_spot_set, cb, client_data);
}

livox_status SendAttitude(const LidarConfig& config, LivoxLidarAsyncControlCallback cb, void* client_data) {
  LivoxLidarInstallAttitude attitude {
    config.extrinsic_param.roll,
    config.extrinsic_param.pitch,
    config.extrinsic_param.yaw,
    config.extrinsic_param.x,
    config.extrinsic_param.y,
    config.extrinsic_param.z
  };
  return SetLivoxLidarInstallAttitude(config.handle, &attitude, cb, client_data);
}

}  // namespace

LidarBringUp::LidarBringUp(const LidarConfig& config) : config_(config) {
  if (config.pcl_data_type.has_value()) {
    commands_.push_back({this, "data type", kConfigDataType, SendDataType});
  }
  if (config.pattern_mode.has_value()) {
    commands_.push_back({this, "scan pattern", kConfigScanPattern, SendScanPattern});
  }
  if (config.blind_spot_set.has_value()) {
    commands_.push_back({this, "blind spot", kConfigBlindSpot, SendBlindSpot});
  }
  commands_.push_back({this, "attitude", 0, SendAttitude});
}

void LidarBringUp::LidarInfoChangeCallback(const uint32_t handle,
                                           const LivoxLidarInfo* /*info*/,
                                           void* client_data) {
  LidarBringUp& self = *static_cast<LidarBringUp*>(client_data);

  if (handle != self.config_.handle) {
    HYPHA_LOG_INFO("found lidar not defined in the user-defined config, ip: {}", IpNumToString(handle));
  } else {
    // set the lidar according to the user-defined config
    // lock for modify the set_bits
    {
      std::lock_guard<std::mutex> lock(self.config_mutex_);
      for (Command& command : self.commands_) {
        self.set_bits_ |= command.config_bit;
        command.send(self.config_, CommandCallback, &command);
        HYPHA_LOG_INFO("set {}, handle: {}", command.name, handle);
      }
      if (!self.set_bits_) {
        self.is_sampling_ = true;
      }
    } // free lock for set_bits
  }

  HYPHA_LOG_INFO("begin to change work mode to 'Normal', handle: {}", handle);
  SetLivoxLidarWorkMode(handle, kLivoxLidarNormal, WorkModeChangedCallback, nullptr);
  EnableLivoxLidarImuData(handle, EnableLivoxLidarImuDataCallback, &self);
  return;
}

void LidarBringUp::WorkModeChangedCallback(livox_status status,
                                           uint32_t handle,
                                           LivoxLidarAsyncControlResponse* /*response*/,
                                           void* /*client_data*/) {
  if (status != kLivoxLidarStatusSuccess) {
    HYPHA_LOG_WARN("failed to change work mode, handle: {}, try again...", handle);
    std::this_thread::sleep_for(std::chrono::seconds(1));
    SetLivoxLidarWorkMode(handle, kLivoxLidarNormal, WorkModeChangedCallback, nullptr);
    return;
  }
  HYPHA_LOG_INFO("successfully change work mode, handle: {}", handle);
  return;
}

void LidarBringUp::CommandCallback(livox_status status, uint32_t handle,
                                   LivoxLidarAsyncControlResponse* /*response*/,
                                   void* client_data) {
  Command& command = *static_cast<Command*>(client_data);
  LidarBringUp& self = *command.bring_up;

  if (status == kLivoxLidarStatusSuccess) {
    std::lock_guard<std::mutex> lock(self.config_mutex_);
    self.set_bits_ &= ~command.config_bit;
    if (!self.set_bits_) {
      self.is_sampling_ = true;
    }
    HYPHA_LOG_INFO("successfully set {}, handle: {}, set_bit: {}", command.name, handle, self.set_bits_);
  } else if (status == kLivoxLidarStatusTimeout) {
    command.send(self.config_, CommandCallback, &command);
    HYPHA_LOG_WARN("set {} timeout, handle: {}, try again...", command.name, handle);
  } else {
    HYPHA_LOG_ERROR("failed to set {}, handle: {}, status: {}", command.name, handle, status);
  }
  return;
}

void LidarBringUp::EnableLivoxLidarImuDataCallback(livox_status status, uint32_t handle,
                                                   LivoxLidarAsyncControlResponse *response,
                                                   void *client_data) {
  if (response == nullptr) {
    HYPHA_LOG_WARN("failed to get response since no lidar IMU sensor found, handle: {}", handle);
    return;
  }

  if (status == kLivoxLidarStatusSuccess) {
    HYPHA_LOG_INFO("successfully enable Livox Lidar imu, ip: {}", IpNumToString(handle));
  } else if (status == kLivoxLidarStatusTimeout) {
    HYPHA_LOG_WARN("enable Livox Lidar imu timeout, ip: {}, try again...", IpNumToString(handle));
    EnableLivoxLidarImuData(handle, EnableLivoxLidarImuDataCallback, client_data);
  } else {
    HYPHA_LOG_ERROR("failed to enable Livox Lidar imu, ip: {}", IpNumToString(handle));
  }
}

}  // namespace livox_hap
