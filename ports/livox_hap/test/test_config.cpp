// The parameter file of the node, and the JSON file that the SDK reads its network from: the
// installed config/livox_hap.toml is the file read, and its values are those of
// config/HAP_config.json of livox_ros_driver2 with the host of the sample.

#include "livox_hap/driver_config.h"

#include <hypha/hypha.h>

#include <gtest/gtest.h>

TEST(DriverConfig, TheShippedFileGivesTheValuesOfTheUpstreamHapSample)
{
    hypha::ConfigContext context{LIVOX_HAP_CONFIG};
    const livox_hap::DriverConfig config = livox_hap::readDriverConfig();

    EXPECT_EQ(config.publish_freq, 10.0);
    EXPECT_EQ(config.frame_id, "livox_frame");
    EXPECT_EQ(config.lidar_net_info.cmd_data_port, 56000);
    EXPECT_EQ(config.lidar_net_info.push_msg_port, 0);
    EXPECT_EQ(config.lidar_net_info.point_data_port, 57000);
    EXPECT_EQ(config.lidar_net_info.imu_data_port, 58000);
    EXPECT_EQ(config.lidar_net_info.log_data_port, 59000);
    EXPECT_EQ(config.host_net_info.cmd_data_ip, "192.168.1.5");
    EXPECT_EQ(config.host_net_info.point_data_port, 57000);
    // 192.168.1.100 as the SDK counts a lidar: the bytes of the address in memory order.
    EXPECT_EQ(config.lidar_config.handle, 0x6401A8C0U);
    EXPECT_EQ(config.lidar_config.pcl_data_type, 1);
    EXPECT_EQ(config.lidar_config.pattern_mode, 0);
    EXPECT_EQ(config.lidar_config.blind_spot_set, 50);
    EXPECT_EQ(config.lidar_config.extrinsic_param.yaw, 0.0F);
    EXPECT_EQ(config.lidar_config.extrinsic_param.z, 0);
}

TEST(DriverConfig, TheSdkConfigurationFileIsTheHapPartOfTheUpstreamJson)
{
    hypha::ConfigContext context{LIVOX_HAP_CONFIG};
    const std::string    json = livox_hap::toSdkConfig(livox_hap::readDriverConfig());

    EXPECT_EQ(json, R"({
  "HAP": {
    "lidar_net_info": {
      "cmd_data_port": 56000,
      "push_msg_port": 0,
      "point_data_port": 57000,
      "imu_data_port": 58000,
      "log_data_port": 59000
    },
    "host_net_info": {
      "cmd_data_ip": "192.168.1.5",
      "cmd_data_port": 56000,
      "push_msg_port": 0,
      "point_data_port": 57000,
      "imu_data_port": 58000,
      "log_data_port": 59000
    }
  }
}
)");
}
