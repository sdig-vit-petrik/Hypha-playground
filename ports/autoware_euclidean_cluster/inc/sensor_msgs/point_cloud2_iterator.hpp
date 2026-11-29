#pragma once

// hypha port: the part of sensor_msgs/point_cloud2_iterator.hpp (ROS 2, sensor_msgs) that the clustering and its test use,
// for the SDK's sensor_msgs::PointCloud2: PointCloud2Iterator, PointCloud2ConstIterator and PointCloud2Modifier. The
// semantics are the package's: an iterator reads the value of a field of each point, `r`, `g` and `b` are the bytes of the
// `rgb` (and `rgba`) field, the modifier lays the fields out one after the other and sizes the data (UPSTREAM.md, "Stand-ins").

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include <cstddef>
#include <cstdint>
#include <stdexcept>
#include <string>
#include <type_traits>

namespace sensor_msgs
{

namespace detail
{
inline size_t sizeOfDatatype(uint8_t datatype)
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
}  // namespace detail

/// An iterator over the values of one field of the points of a cloud.
template <typename T, typename Cloud>
class PointCloud2IteratorBase
{
public:
  PointCloud2IteratorBase(Cloud & cloud, const std::string & field_name)
  {
    size_t offset = 0;
    bool found = false;
    for (const auto & field : cloud.fields) {
      if (field.name == field_name) {
        offset = field.offset;
        found = true;
        break;
      }
    }
    if (!found && (field_name == "r" || field_name == "g" || field_name == "b" || field_name == "a")) {
      // the bytes of the packed colour, as the package reads them (little endian: b, g, r, a)
      for (const auto & field : cloud.fields) {
        if (field.name == "rgb" || field.name == "rgba") {
          offset = field.offset + (field_name == "b" ? 0 : field_name == "g" ? 1 : field_name == "r" ? 2 : 3);
          found = true;
          break;
        }
      }
    }
    if (!found) {
      throw std::runtime_error("Field " + field_name + " does not exist");
    }
    point_step_ = cloud.point_step;
    data_ = cloud.data.data() + offset;
    end_ = cloud.data.data() + static_cast<size_t>(cloud.width) * cloud.height * cloud.point_step + offset;
  }

  T & operator*() const { return *reinterpret_cast<T *>(data_); }
  PointCloud2IteratorBase & operator++()
  {
    data_ += point_step_;
    return *this;
  }
  bool operator!=(const PointCloud2IteratorBase & other) const { return data_ != other.data_; }
  bool operator==(const PointCloud2IteratorBase & other) const { return data_ == other.data_; }

  PointCloud2IteratorBase end() const
  {
    PointCloud2IteratorBase result = *this;
    result.data_ = end_;
    return result;
  }

private:
  using Byte = std::conditional_t<std::is_const_v<T>, const uint8_t, uint8_t>;
  Byte * data_{nullptr};
  Byte * end_{nullptr};
  size_t point_step_{0};
};

template <typename T>
using PointCloud2Iterator = PointCloud2IteratorBase<T, msg::PointCloud2>;
template <typename T>
using PointCloud2ConstIterator = PointCloud2IteratorBase<const T, const msg::PointCloud2>;

/// The layout and the size of the data of a cloud.
class PointCloud2Modifier
{
public:
  explicit PointCloud2Modifier(msg::PointCloud2 & cloud) : cloud_(cloud) {}

  /// The fields, as (name, count, datatype) triples one after the other: each at the offset the last one ended at.
  template <typename... Args>
  void setPointCloud2Fields(int n_fields, Args... args)
  {
    cloud_.fields.clear();
    cloud_.fields.reserve(static_cast<size_t>(n_fields));
    uint32_t offset = 0;
    addFields(offset, args...);
    cloud_.point_step = offset;
    resize(cloud_.width * cloud_.height);
  }

  void resize(size_t size)
  {
    cloud_.data.resize(size * cloud_.point_step);
    cloud_.width = static_cast<uint32_t>(size);
    cloud_.height = 1;
    cloud_.row_step = static_cast<uint32_t>(cloud_.point_step * size);
  }

private:
  void addFields(uint32_t &) {}

  template <typename... Rest>
  void addFields(uint32_t & offset, const std::string & name, int count, int datatype, Rest... rest)
  {
    msg::PointField field;
    field.name = name;
    field.count = static_cast<uint32_t>(count);
    field.datatype = static_cast<uint8_t>(datatype);
    field.offset = offset;
    offset += static_cast<uint32_t>(count) * static_cast<uint32_t>(detail::sizeOfDatatype(field.datatype));
    cloud_.fields.push_back(field);
    addFields(offset, rest...);
  }

  msg::PointCloud2 & cloud_;
};

}  // namespace sensor_msgs
