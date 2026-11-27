#ifndef MRS_UAV_TICKER_H
#define MRS_UAV_TICKER_H

#include <hypha_base/time.h>

#include <cstdint>
#include <optional>
#include <stdexcept>

namespace mrs_uav_managers
{

/// The timer of a plugin that has no thread: a grid of instants one period apart, anchored at the
/// first poll. `poll(now)` says how many instants have passed since the previous poll, so a body
/// that upstream ran from a ROS timer runs the same number of times in the host's step. A step
/// that comes late finds more than one, one that comes early none; the grid does not drift.
class Ticker {

public:
  explicit Ticker(hypha::Duration period) : period_(period) {

    if (period.nanos() <= 0) {
      throw std::invalid_argument("a ticker period must be positive");
    }
  }

  /// The number of instants of the grid in (the previous poll, now]. The first poll anchors the
  /// grid at `now` and gives none.
  uint32_t poll(hypha::Time now) {

    if (!due_) {
      due_ = now + period_;
      return 0;
    }

    uint32_t ticks = 0;

    while (now >= *due_) {
      due_ = *due_ + period_;
      ticks++;
    }

    return ticks;
  }

private:
  hypha::Duration            period_;
  std::optional<hypha::Time> due_;
};

}  // namespace mrs_uav_managers

#endif
