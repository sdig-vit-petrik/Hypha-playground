#pragma once

// The part of pcl_conversions (ros-perception/perception_pcl, a ROS package) that the ground filter and its test call,
// for the SDK's PointCloud2: pcl::getFieldIndex, toROSMsg and fromROSMsg, on the PCL point types of
// autoware_point_types (registered with PCL's field traits). A cloud is a message or a view of one.

#include <hypha/view.h>

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <pcl/common/io.h>
#include <pcl/point_cloud.h>

#include <cstring>
#include <string>
#include <vector>

namespace pcl
{
/// The size in bytes of one value of a PointField datatype (INT8 1, UINT8 2, INT16 3, UINT16 4, INT32 5, UINT32 6,
/// FLOAT32 7, FLOAT64 8).
inline size_t fieldValueSize(uint8_t datatype)
{
  switch (datatype) {
    case 1:
    case 2: return 1;
    case 3:
    case 4: return 2;
    case 8: return 8;
    default: return 4;
  }
}

template <typename Cloud>
inline int getFieldIndexOf(const Cloud & cloud, const std::string & field_name)
{
  for (size_t i = 0; i < cloud.fields.size(); ++i) {
    if (cloud.fields[i].name == field_name) {
      return static_cast<int>(i);
    }
  }
  return -1;
}

inline int getFieldIndex(const sensor_msgs::msg::PointCloud2 & cloud, const std::string & field_name)
{
  return getFieldIndexOf(cloud, field_name);
}

inline int getFieldIndex(const hypha::View<sensor_msgs::msg::PointCloud2> & cloud, const std::string & field_name)
{
  return getFieldIndexOf(cloud, field_name);
}

/// A PCL cloud as a message: its fields from PCL's traits, its points as they are in memory.
template <typename T>
void toROSMsg(const pcl::PointCloud<T> & cloud, sensor_msgs::msg::PointCloud2 & msg)
{
  msg.height = cloud.height;
  msg.width = cloud.width;
  msg.is_dense = cloud.is_dense;
  msg.is_bigendian = false;
  msg.point_step = sizeof(T);
  msg.row_step = static_cast<uint32_t>(sizeof(T) * msg.width);
  msg.fields.clear();
  for (const auto & field : pcl::getFields<T>()) {
    sensor_msgs::msg::PointField out;
    out.name = field.name;
    out.offset = field.offset;
    out.datatype = field.datatype;
    out.count = field.count;
    msg.fields.push_back(out);
  }
  msg.data.resize(static_cast<size_t>(msg.row_step) * msg.height);
  if (!msg.data.empty()) {
    std::memcpy(msg.data.data(), cloud.points.data(), msg.data.size());
  }
}

/// A message as a PCL cloud: the points are read by the offsets of the fields that PCL's traits name.
template <typename T>
void fromROSMsg(const sensor_msgs::msg::PointCloud2 & msg, pcl::PointCloud<T> & cloud)
{
  cloud.width = msg.width;
  cloud.height = msg.height;
  cloud.is_dense = msg.is_dense;
  cloud.points.resize(static_cast<size_t>(msg.width) * msg.height);
  const auto fields = pcl::getFields<T>();
  for (size_t i = 0; i < cloud.points.size(); ++i) {
    const uint8_t * source = msg.data.data() + i * msg.point_step;
    uint8_t * target = reinterpret_cast<uint8_t *>(&cloud.points[i]);
    for (const auto & field : fields) {
      const int at = getFieldIndexOf(msg, field.name);
      if (at < 0) {
        continue;
      }
      std::memcpy(target + field.offset, source + msg.fields[static_cast<size_t>(at)].offset, fieldValueSize(field.datatype) * field.count);
    }
  }
}
}  // namespace pcl
