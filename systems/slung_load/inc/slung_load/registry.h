#pragma once

/// @file
/// Registry: the parts of one kind that can take each other's place, by the names that a config file calls them. All of them are compiled in; which one flies
/// is a word in a file.

#include <functional>
#include <map>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace slung_load {

/// @tparam Part  what they have in common
/// @tparam Args  what each is made from
template<class Part, class... Args>
class Registry
{
public:
  using Maker = std::function<std::unique_ptr<Part>(const Args&...)>;

  /// @param kind  what a part of it is called when one is asked for that does not exist
  explicit Registry(std::string kind) : kind_(std::move(kind)) {}

  /// @throws std::logic_error if there is one of that name.
  Registry& add(const std::string& name, Maker maker)
  {
    if (!makers_.emplace(name, std::move(maker)).second) {
      throw std::logic_error("two of kind '" + kind_ + "' are called '" + name + "'");
    }
    return *this;
  }
  /// @throws std::invalid_argument, which says what there is, for a name that nobody has.
  std::unique_ptr<Part> make(const std::string& name, const Args&... args) const
  {
    const auto found = makers_.find(name);
    if (found == makers_.end()) {
      std::string known;
      for (const std::string& each : this->names()) {
        known += (known.empty() ? "" : ", ") + each;
      }
      throw std::invalid_argument("no " + kind_ + " is called '" + name + "'; there are: " + known);
    }
    return found->second(args...);
  }
  std::vector<std::string> names() const
  {
    std::vector<std::string> all;
    for (const auto& [name, maker] : makers_) {
      all.push_back(name);
    }
    return all;
  }

private:
  std::string                  kind_;
  std::map<std::string, Maker> makers_;
};

}  // namespace slung_load
