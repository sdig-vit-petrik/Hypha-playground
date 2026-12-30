#include "play_catch/tracker.h"

#include <hypha/companions/node_state.h>

#include "play_catch/catch_planner.h"

#include <algorithm>

namespace play_catch {

namespace {

constexpr long kStateEvery = 4;  // pushes

}  // namespace

Tracker::Tracker() : setup_(Setup::load(hypha::config().path("world_file"))), tracker_(setup_)
{
  this->setTrigger(push);
}

hypha::State Tracker::step(const hypha::CycleTime&)
{
  bool due = false;
  for (const play_catch_msgs::BallPush& sample : push.samples()) {
    tracker_.push(slung_load::seconds(sample.header.stamp), sample.size);
    due = due || pushes_++ % kStateEvery == 0;
  }
  for (const slung_load_msgs::Ranges& sample : ranges.samples()) {
    Ranges measured;
    std::ranges::copy(sample.range, measured.begin());
    tracker_.ranges(slung_load::seconds(sample.header.stamp), measured);
  }
  if (lies.fresh()) {
    tracker_.lies(slung_load::fromMessage(lies->point), CatchPlanner::kLiesOff);
  }
  if (due) {
    state.send(toMessage(tracker_.state(), tracker_.crossing(setup_.wait.z())));
  }
  return hypha::companions::stateOf(push, "push of the ball", ranges, "range to the ball");
}

}  // namespace play_catch
