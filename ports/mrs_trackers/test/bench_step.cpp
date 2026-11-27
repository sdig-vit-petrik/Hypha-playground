// The time of one update() of each tracker and of one step of the host, measured in a loop on this
// machine (steady clock around each call). Not a test: build/mrs_trackers/tracker_bench.

#include "tracker_rig.h"

#include <hypha/testing.h>

#include <mrs_uav_managers/null_tracker.h>
#include <tracker_host/tracker_host.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;

void report(const char *name, std::vector<double> &micros) {

  std::sort(micros.begin(), micros.end());
  std::printf("%-44s n %zu  median %.2f us  p99 %.2f us  worst %.2f us\n", name, micros.size(), micros[micros.size() / 2],
              micros[micros.size() * 99 / 100], micros.back());
}

template <typename Call>
double timed(Call &&call) {

  const auto begin = Clock::now();
  call();
  return std::chrono::duration<double, std::micro>(Clock::now() - begin).count();
}

}  // namespace

int main() {

  constexpr int kSteps = 200000;

  {
    mrs_uav_trackers::line_tracker::LineTracker tracker(rig::lineTrackerConfig());
    rig::Flight                                 flight(tracker);
    flight.settle();
    tracker.activate({});

    std::vector<double> micros;
    for (int i = 0; i < kSteps; i++) {
      if (i % 3000 == 0) {
        mrs_msgs::Reference reference;
        reference.position.x = (i / 3000) % 2 ? 30.0 : -30.0;
        reference.position.z = 3.0;
        tracker.setReference(reference);
      }
      micros.push_back(timed([&] { flight.step(); }));
    }
    report("LineTracker::update (flying, closed loop)", micros);
  }

  {
    mrs_uav_managers::NullTracker tracker;
    rig::Flight                   flight(tracker);

    std::vector<double> micros;
    for (int i = 0; i < kSteps; i++) {
      micros.push_back(timed([&] { flight.step(); }));
    }
    report("NullTracker::update", micros);
  }

  {
    hypha::ConfigContext                configuration(TRACKER_HOST_CONFIG);
    tracker_host::TrackerHost           host;
    hypha::testing::StepHarness         harness(host);
    mrs_msgs::UavState                  state = rig::stateOf(0, 0, 2, 0);

    const auto step = [&](int i) {
      const hypha::CycleTime time = rig::stepAt(20'000'000'000 + int64_t(i) * rig::kPeriod);
      harness.deliver(host.uav_state, {state}, time.now);
      harness.step(host, time);
      const auto &sent = harness.sent(host.tracker_cmd);
      if (!sent.empty()) {
        const auto &c = sent.front();
        state = rig::stateOf(c.position.x, c.position.y, c.position.z, c.heading, c.velocity.x, c.velocity.y, c.velocity.z);
      }
    };

    step(0);
    harness.set(host.switch_tracker, {std_msgs::String{"LineTracker"}});
    step(1);
    mrs_msgs::Reference reference;
    reference.position.x = 1e6;
    reference.position.z = 3.0;
    harness.set(host.goto_reference, {reference});
    step(2);

    std::vector<double> micros;
    for (int i = 3; i < kSteps; i++) {
      micros.push_back(timed([&] { step(i); }));
    }
    report("TrackerHost::step (harness, LineTracker, 1 cmd)", micros);
  }

  return 0;
}
