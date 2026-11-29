#pragma once

// hypha port: the parameters of the node. The core declares each one through `NodeParametersInterface::declare_parameter` (a name,
// a type) and reads the value that comes back; here the node gives the interface the function that answers (the TOML file of
// the node), so the core does not know Hypha's configuration (UPSTREAM.md, "Stand-ins"). Written for the port, not taken from rclcpp.

#include <cstdint>
#include <functional>
#include <stdexcept>
#include <string>
#include <variant>

namespace rcl_interfaces::msg
{
struct ParameterDescriptor
{
};
}  // namespace rcl_interfaces::msg

namespace rclcpp
{
enum class ParameterType : uint8_t {
  PARAMETER_BOOL,
  PARAMETER_INTEGER,
  PARAMETER_DOUBLE,
  PARAMETER_STRING,
};

class ParameterValue
{
public:
  using Variant = std::variant<bool, int64_t, double, std::string>;

  ParameterValue(bool value) : value_(value) {}                            // NOLINT(runtime/explicit)
  ParameterValue(int64_t value) : value_(value) {}                         // NOLINT(runtime/explicit)
  ParameterValue(double value) : value_(value) {}                          // NOLINT(runtime/explicit)
  ParameterValue(const std::string & value) : value_(value) {}             // NOLINT(runtime/explicit)

  ParameterType get_type() const { return static_cast<ParameterType>(value_.index()); }

  template <typename T>
  const T & get() const
  {
    return std::get<T>(value_);
  }

private:
  Variant value_;
};

namespace node_interfaces
{
class NodeParametersInterface
{
public:
  /// The value of a parameter of a name and a type; throws when there is none.
  using Source = std::function<ParameterValue(const std::string & name, ParameterType type)>;

  explicit NodeParametersInterface(Source source) : source_(std::move(source)) {}

  ParameterValue declare_parameter(
    const std::string & name, ParameterType type, const rcl_interfaces::msg::ParameterDescriptor &,
    bool)
  {
    return source_(name, type);
  }

private:
  Source source_;
};
}  // namespace node_interfaces
}  // namespace rclcpp
