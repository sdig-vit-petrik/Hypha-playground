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

// What the driver asks of a lidar once the SDK has found it: the settings of its configuration,
// the work mode and the IMU. The callbacks of livox_lidar_callback.cpp for one lidar.

#ifndef LIVOX_HAP_LIDAR_BRING_UP_H_
#define LIVOX_HAP_LIDAR_BRING_UP_H_

#include "livox_hap/driver_config.h"

#include <livox_lidar_api.h>

#include <atomic>
#include <cstdint>
#include <mutex>
#include <vector>

namespace livox_hap {

typedef enum {
  kConfigDataType = 1 << 0,
  kConfigScanPattern = 1 << 1,
  kConfigBlindSpot = 1 << 2,
} LivoxLidarConfigCodeBit;

class LidarBringUp {
 public:
  explicit LidarBringUp(const LidarConfig& config);

  /** The SDK's callback for a lidar it has found; @p client_data is the LidarBringUp. */
  static void LidarInfoChangeCallback(const uint32_t handle, const LivoxLidarInfo* info,
                                      void* client_data);

  /** True once the lidar has acknowledged every setting of the configuration. */
  bool IsSampling() const { return is_sampling_; }

 private:
  /** A command that is sent again when the lidar does not answer it. */
  struct Command {
    LidarBringUp* bring_up;
    const char* name;
    uint32_t config_bit;  /**< Its bit of set_bits_ until it is acknowledged, or 0. */
    livox_status (*send)(const LidarConfig& config, LivoxLidarAsyncControlCallback cb, void* client_data);
  };

  static void CommandCallback(livox_status status, uint32_t handle,
                              LivoxLidarAsyncControlResponse* response, void* client_data);
  static void WorkModeChangedCallback(livox_status status, uint32_t handle,
                                      LivoxLidarAsyncControlResponse* response, void* client_data);
  static void EnableLivoxLidarImuDataCallback(livox_status status, uint32_t handle,
                                              LivoxLidarAsyncControlResponse* response, void* client_data);

  const LidarConfig config_;
  std::vector<Command> commands_;
  std::mutex config_mutex_;
  uint32_t set_bits_ = 0;
  std::atomic<bool> is_sampling_{false};
};

}  // namespace livox_hap

#endif  // LIVOX_HAP_LIDAR_BRING_UP_H_
