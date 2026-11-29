#pragma once

// hypha port: the one function of fmt that the core calls, fmt::format of a format string that is known at run time or
// compile time, as std::vformat of the standard library (UPSTREAM.md, "Stand-ins"). The replacement fields are the ones of
// the core ({:.3f}, {:.4f}, {:f}, {}), which std::format reads as fmt does.

#include <format>
#include <string>
#include <string_view>

namespace fmt
{

template <typename... Args>
std::string format(std::string_view format_string, const Args &... args)
{
  return std::vformat(format_string, std::make_format_args(args...));
}

}  // namespace fmt
