// The numbers of a control output, in the order of its message, for the reference comparison: the same
// header is compiled into the port's test and into the executable that runs upstream's controller, so the
// two write the same row for the same command. The two sides have their own ControlOutput (the port's
// and upstream's) and their own message classes of the same names; the function reads only the field names.

#ifndef MRS_CONTROLLERS_TEST_OUTPUT_NUMBERS_H
#define MRS_CONTROLLERS_TEST_OUTPUT_NUMBERS_H

#include <cstdint>
#include <string>
#include <variant>
#include <vector>

namespace output_numbers
{

/// What a step gave: nothing, or the index of the modality in the variant, the stamp (ns) and the fields of the message.
struct Row
{
  bool                has_output = false;
  size_t              modality   = 0;
  std::vector<double> numbers;
  std::string         controller;  // diagnostics.controller
};

template <typename Stamp>
double nanos(const Stamp &stamp) {
  return static_cast<double>(static_cast<std::int64_t>(stamp.secs) * 1'000'000'000 + stamp.nsecs);
}

template <typename Cmd>
std::vector<double> numbersOf(const Cmd &cmd) {

  std::vector<double> out;

  if constexpr (requires { cmd.header; }) {
    out.push_back(nanos(cmd.header.stamp));
  } else {
    out.push_back(nanos(cmd.stamp));
  }

  if constexpr (requires { cmd.motors; }) {
    for (const auto motor : cmd.motors) {
      out.push_back(motor);
    }
  } else if constexpr (requires { cmd.roll; }) {
    out.insert(out.end(), {cmd.roll, cmd.pitch, cmd.yaw, cmd.throttle});
  } else if constexpr (requires { cmd.body_rate; }) {
    out.insert(out.end(), {cmd.body_rate.x, cmd.body_rate.y, cmd.body_rate.z, cmd.throttle});
  } else if constexpr (requires { cmd.orientation; }) {
    out.insert(out.end(), {cmd.orientation.x, cmd.orientation.y, cmd.orientation.z, cmd.orientation.w, cmd.throttle});
  } else if constexpr (requires { cmd.acceleration; }) {
    out.insert(out.end(), {cmd.acceleration.x, cmd.acceleration.y, cmd.acceleration.z});
    if constexpr (requires { cmd.heading_rate; }) {
      out.push_back(cmd.heading_rate);
    } else {
      out.push_back(cmd.heading);
    }
  } else if constexpr (requires { cmd.velocity; }) {
    out.insert(out.end(), {cmd.velocity.x, cmd.velocity.y, cmd.velocity.z});
    if constexpr (requires { cmd.heading_rate; }) {
      out.push_back(cmd.heading_rate);
    } else {
      out.push_back(cmd.heading);
    }
  } else if constexpr (requires { cmd.position; }) {
    out.insert(out.end(), {cmd.position.x, cmd.position.y, cmd.position.z, cmd.heading});
  }

  return out;
}

template <typename Output>
Row rowOf(const Output &output) {

  Row row;
  row.controller = output.diagnostics.controller;

  if (output.control_output) {
    row.has_output = true;
    row.modality   = output.control_output->index();
    row.numbers    = std::visit([](const auto &cmd) { return numbersOf(cmd); }, *output.control_output);
  }

  return row;
}

}  // namespace output_numbers

#endif
