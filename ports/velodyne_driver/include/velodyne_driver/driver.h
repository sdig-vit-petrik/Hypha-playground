// Copyright (C) 2012 Austin Robot Technology, Jack O'Quin
// All rights reserved.
//
// Software License Agreement (BSD License 2.0)
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions
// are met:
//
//  * Redistributions of source code must retain the above copyright
//    notice, this list of conditions and the following disclaimer.
//  * Redistributions in binary form must reproduce the above
//    copyright notice, this list of conditions and the following
//    disclaimer in the documentation and/or other materials provided
//    with the distribution.
//  * Neither the name of {copyright_holder} nor the names of its
//    contributors may be used to endorse or promote products derived
//    from this software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS
// "AS IS" AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT
// LIMITED TO, THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS
// FOR A PARTICULAR PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE
// COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT,
// INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING,
// BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;
// LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
// CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT
// LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN
// ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.

#ifndef VELODYNE_DRIVER_DRIVER_H
#define VELODYNE_DRIVER_DRIVER_H

#include <atomic>
#include <memory>
#include <string>
#include <thread>

#include <hypha/diagnostic_functions.h>
#include <hypha/diagnostic_updater.h>
#include <hypha/hypha.h>
#include <diagnostic_msgs/DiagnosticArray.h>
#include <velodyne_msgs/VelodyneScan.h>

#include <optional>

#include <velodyne_driver/input.h>

namespace velodyne_driver
{

class VelodyneDriver final : public hypha::ApplicationNode
{
public:
  VelodyneDriver();
  ~VelodyneDriver() override;

  // The output topic is created here, before the worker thread starts.
  void setup(hypha::Node& node) override;
  // Starts the worker thread once every start-up check has passed.
  void started(hypha::Node& node) override;

  bool poll(void);

private:
  // Loop of the worker thread: poll until the node stops or the end of file.
  void readLoop();
  // Dynamic reconfigure is not ported: the parameters are read once from the parameter
  // file, by design.

  // configuration parameters
  struct
  {
    std::string frame_id;            // tf frame ID
    std::string model;               // device model name
    int    npackets;                 // number of packets to collect
    double rpm;                      // device rotation rate (RPMs)
    int cut_angle;                   // cutting angle in 1/100°
    double time_offset;              // time in seconds added to each velodyne time stamp
    bool enabled;                    // polling is enabled
    bool timestamp_first_packet;
  }
  config_;

  std::unique_ptr<Input> input_;
  hypha::Publisher<velodyne_msgs::VelodyneScan> output_;
  int last_azimuth_;

  std::atomic<bool> stopping_{false};
  std::thread worker_;

  /* diagnostics updater: published on `diagnostics` by the worker, which owns the publisher;
     made in setup(), where the publisher is */
  std::string device_name_;
  double diag_min_freq_;
  double diag_max_freq_;
  double diagnostic_frequency_tolerance_;
  hypha::Publisher<diagnostic_msgs::DiagnosticArray> diagnostics_output_;
  std::optional<hypha::DiagnosticUpdater> diagnostics_;
  std::optional<hypha::TopicDiagnostic> diag_topic_;
};

}  // namespace velodyne_driver

#endif  // VELODYNE_DRIVER_DRIVER_H
