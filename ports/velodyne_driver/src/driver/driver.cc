// Copyright (C) 2007, 2009-2012 Austin Robot Technology, Patrick Beeson, Jack O'Quin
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

/** \file
 *
 *  Driver implementation for the Velodyne 3D LIDARs, ported from the ROS 1 driver
 */

#include <chrono>
#include <string>
#include <cmath>
#include <thread>

#include <hypha/hypha.h>
#include <velodyne_msgs/VelodyneScan.h>

#include "velodyne_driver/driver.h"

HYPHA_LOG_MODULE_INIT("velodyne_driver")

namespace velodyne_driver
{

VelodyneDriver::VelodyneDriver()
{
  // read the parameters once, from the parameter file
  config_.frame_id = hypha::config().required<std::string>("frame_id");

  // get model name, validate string, determine packet rate
  config_.model = hypha::config().required<std::string>("model");
  double packet_rate;                   // packet frequency (Hz)
  std::string model_full_name;
  if ((config_.model == "VLS128") )
  {
    packet_rate = 6253.9;     //  3 firing cycles in a data packet. 3 x 53.3 μs = 0.1599 ms is the accumulation delay per packet.
                            //   1 packet/0.1599 ms = 6253.9 packets/second

    model_full_name = config_.model;
  }
  else if ((config_.model == "64E_S2") ||
      (config_.model == "64E_S2.1"))    // generates 1333312 points per second
    {                                   // 1 packet holds 384 points
      packet_rate = 3472.17;            // 1333312 / 384
      model_full_name = std::string("HDL-") + config_.model;
    }
  else if (config_.model == "64E")
    {
      packet_rate = 2600.0;
      model_full_name = std::string("HDL-") + config_.model;
    }
  else if (config_.model == "64E_S3") // generates 2222220 points per second (half for strongest and half for lastest)
    {                                 // 1 packet holds 384 points
      packet_rate = 5787.03;          // 2222220 / 384
      model_full_name = std::string("HDL-") + config_.model;
    }
  else if (config_.model == "32E")
    {
      packet_rate = 1808.0;
      model_full_name = std::string("HDL-") + config_.model;
    }
    else if (config_.model == "32C")
    {
      packet_rate = 1507.0;
      model_full_name = std::string("VLP-") + config_.model;
    }
  else if (config_.model == "VLP16")
    {
      packet_rate = 754;             // 754 Packets/Second for Last or Strongest mode 1508 for dual (VLP-16 User Manual)
      model_full_name = "VLP-16";
    }
  else
    {
      HYPHA_LOG_ERROR("unknown Velodyne LIDAR model: {}", config_.model);
      packet_rate = 2600.0;
    }
  device_name_ = std::string("Velodyne ") + model_full_name;

  config_.rpm = hypha::config().required<double>("rpm", hypha::constraints::positive());
  HYPHA_LOG_INFO("{} rotating at {} RPM", device_name_, config_.rpm);
  double frequency = (config_.rpm / 60.0);     // expected Hz rate

  // default number of packets for each scan is a single revolution
  // (fractions rounded up)
  config_.npackets = (int) ceil(packet_rate / frequency);
  config_.npackets = hypha::config().optional<int>("npackets", config_.npackets);
  HYPHA_LOG_INFO("publishing {} packets per scan", config_.npackets);

  // if we are timestamping based on the first or last packet in the scan
  config_.timestamp_first_packet = hypha::config().required<bool>("timestamp_first_packet");
  if (config_.timestamp_first_packet)
    HYPHA_LOG_INFO("Setting velodyne scan start time to timestamp of first packet");

  std::string dump_file = hypha::config().required<std::string>("pcap");

  double cut_angle = hypha::config().required<double>("cut_angle");
  if (cut_angle < 0.0)
  {
    HYPHA_LOG_INFO("Cut at specific angle feature deactivated.");
  }
  else if (cut_angle < (2*M_PI))
  {
      HYPHA_LOG_INFO("Cut at specific angle feature activated. "
        "Cutting velodyne points always at {} rad.", cut_angle);
  }
  else
  {
    HYPHA_LOG_ERROR("cut_angle parameter is out of range. Allowed range is "
    "between 0.0 and 2*PI or negative values to deactivate this feature.");
    cut_angle = -0.01;
  }

  // Convert cut_angle from radian to one-hundredth degree,
  // which is used in velodyne packets
  config_.cut_angle = int((cut_angle*360/(2*M_PI))*100);

  int udp_port = hypha::config().required<int>("port", hypha::constraints::range(1, 65535));

  // the parameters are read once: no dynamic reconfigure server (by design)
  // initialize diagnostics (the updater and the topic diagnostic are made in setup(), with their
  // publisher)
  const double diag_freq = packet_rate/config_.npackets;
  diag_max_freq_ = diag_freq;
  diag_min_freq_ = diag_freq;
  HYPHA_LOG_INFO("expected frequency: {:.3f} (Hz)", diag_freq);

  diagnostic_frequency_tolerance_ = hypha::config().required<double>(
      "diagnostic_frequency_tolerance", hypha::constraints::nonNegative());

  config_.time_offset = hypha::config().required<double>("time_offset", hypha::constraints::range(-1.0, 1.0));
  config_.enabled = hypha::config().required<bool>("enabled");

  // open Velodyne input device or file
  if (dump_file != "")                  // have PCAP file?
    {
      // read data from packet capture file
      input_.reset(new velodyne_driver::InputPCAP(udp_port, packet_rate, dump_file));
    }
  else
    {
      // read data from live socket
      input_.reset(new velodyne_driver::InputSocket(udp_port));
    }

  last_azimuth_ = -1;
}

VelodyneDriver::~VelodyneDriver()
{
  this->stopping_ = true;
  if (this->worker_.joinable()) {
    this->worker_.join();
  }
}

void VelodyneDriver::setup()
{
  // diagnostics: the rate and the stamp age of the scans, as upstream
  this->diagnostics_.emplace(this->diagnostics_output_);
  this->diagnostics_->setHardwareID(device_name_);
  this->diag_topic_.emplace("velodyne_packets", *this->diagnostics_,
                            hypha::FrequencyStatusParam(&diag_min_freq_, &diag_max_freq_,
                                                        diagnostic_frequency_tolerance_, 10),
                            hypha::TimeStampStatusParam());
  // The worker rings the bell for each scan. Upstream updated the diagnostics on each timeout of
  // the read, also with no scan: a silence of half a second of the bell runs a step for it.
  this->bell_ = this->addBell(hypha::Duration::fromMillis(500));
}

void VelodyneDriver::started()
{
  this->worker_ = std::thread(&VelodyneDriver::readLoop, this);
}

// The main loop of the ROS 1 node, on the worker thread: poll until the node stops. The worker
// never calls hypha, except Bell::ring().
void VelodyneDriver::readLoop()
{
  while (!this->stopping_) {
    try {
      // poll device until end of file
      bool polled_ = this->poll();
      if (!polled_)
        HYPHA_LOG_ERROR_THROTTLE(1.0, "Velodyne - Failed to poll device.");
    } catch (const std::exception& error) {
      // an exception that leaves a thread ends the process: fail the run instead
      this->failRun(error.what());
      return;
    }
  }
}

void VelodyneDriver::handOver(velodyne_msgs::VelodyneScan&& scan)
{
  {
    const std::lock_guard<std::mutex> lock(this->scans_mutex_);
    if (this->scans_.size() >= kScanQueueDepth) {
      this->scans_.pop_front();
      ++this->scans_dropped_;
      HYPHA_LOG_WARN_THROTTLE(1.0, "hand-over full: dropped the oldest scan ({} so far)", this->scans_dropped_);
    }
    this->scans_.push_back(std::move(scan));
  }
  // An error means the node is gone: the destructor joins this thread next.
  static_cast<void>(this->bell_.ring());
}

// The step: what the worker read goes out, the diagnostics run.
void VelodyneDriver::step(const hypha::CycleTime& /*time*/)
{
  std::deque<velodyne_msgs::VelodyneScan> scans;
  {
    const std::lock_guard<std::mutex> lock(this->scans_mutex_);
    scans.swap(this->scans_);
  }
  for (const velodyne_msgs::VelodyneScan& scan : scans) {
    this->output_.send(scan);
    // notify diagnostics that a message has been published, updating its status
    diag_topic_->tick(scan.header.stamp);
  }
  this->diagnostics_->update();
}

/** poll the device
 *
 *  @returns true unless end of file reached
 */
bool VelodyneDriver::poll(void)
{
  if (!config_.enabled) {
    // If we are not enabled exit once a second to let the caller handle
    // anything it might need to, such as if it needs to exit.
    std::this_thread::sleep_for(std::chrono::seconds(1));
    return true;
  }

  // Allocate a new shared pointer for zero-copy sharing with other nodelets.
  velodyne_msgs::VelodyneScanPtr scan(new velodyne_msgs::VelodyneScan);

  if( config_.cut_angle >= 0) //Cut at specific angle feature enabled
  {
    scan->packets.reserve(config_.npackets);
    velodyne_msgs::VelodynePacket tmp_packet;
    while(true)
    {
      while(true)
      {
        int rc = input_->getPacket(&tmp_packet, config_.time_offset);
        if (rc == 1) break;       // got a full packet?
        if (rc < 0) return false; // end of file reached?
        if (rc == 0) {            //timeout?
          // upstream's diagnostics timer, while no packet comes: the bell's silence limit, in the step
          continue;
        }
      }
      scan->packets.push_back(tmp_packet);

      // Extract base rotation of first block in packet
      std::size_t azimuth_data_pos = 100*0+2;
      int azimuth = *( (u_int16_t*) (&tmp_packet.data[azimuth_data_pos]));

      //if first packet in scan, there is no "valid" last_azimuth_
      if (last_azimuth_ == -1) {
      	 last_azimuth_ = azimuth;
      	 continue;
      }
      if((last_azimuth_ < config_.cut_angle && config_.cut_angle <= azimuth)
      	 || ( config_.cut_angle <= azimuth && azimuth < last_azimuth_)
      	 || (azimuth < last_azimuth_ && last_azimuth_ < config_.cut_angle))
      {
        last_azimuth_ = azimuth;
        break; // Cut angle passed, one full revolution collected
      }
      last_azimuth_ = azimuth;
    }
  }
  else // standard behaviour
  {
  // Since the velodyne delivers data at a very high rate, keep
  // reading and publishing scans as fast as possible.
    scan->packets.resize(config_.npackets);
    for (int i = 0; i < config_.npackets; ++i)
    {
      while (true)
        {
          // keep reading until full packet received
          int rc = input_->getPacket(&scan->packets[i], config_.time_offset);
          if (rc == 1) break;       // got a full packet?
          if (rc < 0) return false; // end of file reached?
          if (rc == 0) {            //timeout?
            // upstream's diagnostics timer, while no packet comes: the bell's silence limit, in the step
            continue;
          }
        }
    }
  }

  // queue the message, with the time of the last packet read, for the step
  HYPHA_LOG_DEBUG("Queueing a full Velodyne scan.");
  if (config_.timestamp_first_packet){
    scan->header.stamp = scan->packets.front().stamp;
  }
  else{
    scan->header.stamp = scan->packets.back().stamp;
  }
  scan->header.frame_id = config_.frame_id;
  this->handOver(std::move(*scan));

  return true;
}

} // namespace velodyne_driver
