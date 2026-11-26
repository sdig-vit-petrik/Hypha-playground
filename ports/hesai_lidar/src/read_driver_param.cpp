/************************************************************************************************
  Copyright(C)2023 Hesai Technology Co., Ltd.
  All code in this repository is released under the terms of the following [Modified BSD License.]
  Modified BSD License:
  Redistribution and use in source and binary forms,with or without modification,are permitted 
  provided that the following conditions are met:
  *Redistributions of source code must retain the above copyright notice,this list of conditions 
   and the following disclaimer.
  *Redistributions in binary form must reproduce the above copyright notice,this list of conditions and 
   the following disclaimer in the documentation and/or other materials provided with the distribution.
  *Neither the names of the University of Texas at Austin,nor Austin Robot Technology,nor the names of 
   other contributors maybe used to endorse or promote products derived from this software without 
   specific prior written permission.
  THIS SOFTWARE IS PROVIDED BY THE COPYRIGH THOLDERS AND CONTRIBUTORS "AS IS" AND ANY EXPRESS OR IMPLIED 
  WARRANTIES,INCLUDING,BUT NOT LIMITED TO,THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A 
  PARTICULAR PURPOSE ARE DISCLAIMED.IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE LIABLE FOR 
  ANY DIRECT,INDIRECT,INCIDENTAL,SPECIAL,EXEMPLARY,OR CONSEQUENTIAL DAMAGES(INCLUDING,BUT NOT LIMITED TO,
  PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES;LOSS OF USE,DATA,OR PROFITS;OR BUSINESS INTERRUPTION)HOWEVER 
  CAUSED AND ON ANY THEORY OF LIABILITY,WHETHER IN CONTRACT,STRICT LIABILITY,OR TORT(INCLUDING NEGLIGENCE 
  OR OTHERWISE)ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,EVEN IF ADVISED OF THE POSSIBILITY OF 
  SUCHDAMAGE.
************************************************************************************************/

/*
 * File: read_driver_param.cpp
 * Description: The driver parameters of the parameter file, from source_drive_common.hpp
 *              of HesaiLidar_ROS_2.0
 */

#include "hesai_lidar/read_driver_param.h"

#include <hypha/hypha.h>

using namespace hesai::lidar;

namespace hesai_lidar {

DriverParam readDriverParam()
{
    DriverParam driver_param;
    const hypha::ConfigView driver_config = hypha::config();
    const hypha::ConfigView lidar_udp_type = hypha::config("lidar_udp_type");
    const hypha::ConfigView pcap_type = hypha::config("pcap_type");
    const hypha::ConfigView serial_type = hypha::config("serial_type");

    // input related
    driver_param.use_gpu = driver_config.optional<bool>("use_gpu", false);
    // 3, the packets of a rosbag, is not ported.
    const int source_type = driver_config.required<int>("source_type", hypha::constraints::range(1, 4));
    if (source_type == DATA_FROM_ROS_PACKET) {
        throw hypha::ConfigError("hypha: parameter 'source_type': 3 (packets from a topic) is not ported");
    }
    driver_param.input_param.source_type = SourceType(source_type);
    if (source_type == 1) {
        driver_param.input_param.device_ip_address = lidar_udp_type.optional<std::string>("device_ip_address", "192.168.1.201");
        driver_param.input_param.udp_port = lidar_udp_type.optional<uint16_t>("udp_port", 2368);
        driver_param.input_param.ptc_port = lidar_udp_type.optional<uint16_t>("ptc_port", 9347);
        driver_param.input_param.multicast_ip_address = lidar_udp_type.optional<std::string>("multicast_ip_address", "");
        driver_param.input_param.use_ptc_connected = lidar_udp_type.optional<bool>("use_ptc_connected", true);
        driver_param.input_param.host_ptc_port = lidar_udp_type.optional<uint16_t>("host_ptc_port", 0);
        driver_param.input_param.correction_file_path = lidar_udp_type.optional<std::string>("correction_file_path", "");
        driver_param.input_param.firetimes_path = lidar_udp_type.optional<std::string>("firetimes_path", "");
        driver_param.input_param.host_ip_address = lidar_udp_type.optional<std::string>("host_ip_address", "192.168.1.100");
        driver_param.input_param.fault_message_port = lidar_udp_type.optional<uint16_t>("fault_message_port", 0);
        driver_param.input_param.standby_mode = lidar_udp_type.optional<int>("standby_mode", -1);
        driver_param.input_param.speed = lidar_udp_type.optional<int>("speed", -1);
        driver_param.input_param.recv_point_cloud_timeout = lidar_udp_type.optional<float>("recv_point_cloud_timeout", -1);
        driver_param.input_param.ptc_connect_timeout = lidar_udp_type.optional<float>("ptc_connect_timeout", -1);
        driver_param.input_param.ptc_mode = PtcMode(lidar_udp_type.optional<int>("ptc_mode", 0));
        driver_param.input_param.certFile = lidar_udp_type.optional<std::string>("certFile", "");
        driver_param.input_param.privateKeyFile = lidar_udp_type.optional<std::string>("privateKeyFile", "");
        driver_param.input_param.caFile = lidar_udp_type.optional<std::string>("caFile", "");
    }
    else {
        driver_config.ignore("lidar_udp_type", "source_type does not select the lidar connection");
    }
    if (source_type == 2) {
        driver_param.input_param.pcap_path = pcap_type.optional<std::string>("pcap_path", "");
        driver_param.input_param.correction_file_path = pcap_type.optional<std::string>("correction_file_path", "");
        driver_param.input_param.firetimes_path = pcap_type.optional<std::string>("firetimes_path", "");
        driver_param.decoder_param.play_rate_ = pcap_type.optional<float>("play_rate_", 1.0);
        driver_param.decoder_param.pcap_play_synchronization = pcap_type.optional<bool>("pcap_play_synchronization", false);
        driver_param.decoder_param.pcap_play_in_loop = pcap_type.optional<bool>("pcap_play_in_loop", false);
    }
    else {
        driver_config.ignore("pcap_type", "source_type does not select a pcap file");
    }
    if (source_type == 4) {
        driver_param.input_param.rs485_com = serial_type.optional<std::string>("rs485_com", "/dev/ttyUSB0");
        driver_param.input_param.rs232_com = serial_type.optional<std::string>("rs232_com", "/dev/ttyUSB1");
        driver_param.input_param.point_cloud_baudrate = serial_type.optional<int>("point_cloud_baudrate", 3125000);
        driver_param.input_param.correction_save_path = serial_type.optional<std::string>("correction_save_path", "");
        driver_param.input_param.correction_file_path = serial_type.optional<std::string>("correction_file_path", "");
    }
    else {
        driver_config.ignore("serial_type", "source_type does not select a serial port");
    }
    driver_param.decoder_param.frame_start_azimuth = driver_config.optional<float>("frame_start_azimuth", -1);
    driver_param.decoder_param.use_timestamp_type = driver_config.optional<uint16_t>("use_timestamp_type", 0);
    // decoder related
    driver_param.decoder_param.thread_num = driver_config.optional<int>("thread_num", 1);
    driver_param.decoder_param.transform_param.use_flag = driver_config.optional<bool>("transform_flag", false);
    driver_param.decoder_param.transform_param.x = driver_config.optional<float>("x", 0);
    driver_param.decoder_param.transform_param.y = driver_config.optional<float>("y", 0);
    driver_param.decoder_param.transform_param.z = driver_config.optional<float>("z", 0);
    driver_param.decoder_param.transform_param.roll = driver_config.optional<float>("roll", 0);
    driver_param.decoder_param.transform_param.pitch = driver_config.optional<float>("pitch", 0);
    driver_param.decoder_param.transform_param.yaw = driver_config.optional<float>("yaw", 0);
    driver_param.decoder_param.fov_start = driver_config.optional<int>("fov_start", -1);
    driver_param.decoder_param.fov_end = driver_config.optional<int>("fov_end", -1);
    driver_param.decoder_param.enable_packet_loss_tool = driver_config.optional<bool>("enable_packet_loss_tool", false);
    driver_param.decoder_param.distance_correction_flag = driver_config.optional<bool>("distance_correction_flag", false);
    driver_param.decoder_param.xt_spot_correction = driver_config.optional<bool>("xt_spot_correction", false);
    driver_param.decoder_param.channel_fov_filter_path = driver_config.optional<std::string>("channel_fov_filter_path", "");
    driver_param.decoder_param.multi_fov_filter_ranges = driver_config.optional<std::string>("multi_fov_filter_ranges", "");
    driver_param.input_param.device_udp_src_port = driver_config.optional<uint16_t>("device_udp_src_port", 0);
    driver_param.input_param.device_fault_port = driver_config.optional<uint16_t>("device_fault_port", 0);
    driver_param.decoder_param.frame_frequency = driver_config.optional<float>("frame_frequency", 0);
    driver_param.decoder_param.default_frame_frequency = driver_config.optional<float>("default_frame_frequency", 10);
    driver_param.decoder_param.echo_mode_filter = driver_config.optional<uint16_t>("echo_mode_filter", 0);

    return driver_param;
}

}  // namespace hesai_lidar
