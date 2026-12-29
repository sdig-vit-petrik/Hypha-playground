#pragma once

/// @file
/// What flies on main: the acados MPC at 20 Hz, whose paths arrive one period later at most, and the tracker of each aircraft at 500 Hz.

#include "law.h"
#include "../test/flight.h"

namespace slung_load::lab {

class Baseline final : public Law
{
public:
  void begin(const Vehicle& vehicle, const Plan& plan, double start) override
  {
    vehicle_ = vehicle, plan_ = plan, start_ = start, k_ = 0;
    pilot_.emplace(*vehicle_);
    controllers_.assign(4, UavController(*vehicle_, test::kGains));
    for (int i = 0; i < 4; ++i) {
      controllers_[i].own(ownPath(*vehicle_, *plan_, start, i));
    }
    sent_.reset();
  }

  Thrusts step(const Sight& sight) override
  {
    if (k_ % 50 == 0 && sight.time - sight.formation_time < 0.1) {
      sent_ = pilot_->step(sight.time, sight.formation_time, sight.formation, *plan_, start_, sight.outside);
      arrives_ = sight.time + 0.02;
    }
    if (sent_ && sight.time >= arrives_ - 1e-9) {
      for (int i = 0; i < 4; ++i) {
        controllers_[i].follow((*sent_)[i]);
      }
      sent_.reset();
    }
    if (k_ % 2 == 0) {
      for (int i = 0; i < 4; ++i) {
        const Aircraft& a = sight.own[i];
        if (const auto thrusts = controllers_[i].step(sight.time, a.state, a.tension, a.felt)) {
          last_[i] = *thrusts;
        }
      }
    }
    ++k_;
    return last_;
  }

private:
  std::optional<Vehicle>                      vehicle_;
  std::optional<Plan>                         plan_;
  double                                      start_{0}, arrives_{0};
  long                                        k_{0};
  std::optional<FormationPilot>               pilot_;
  std::vector<UavController>                  controllers_;
  std::optional<FormationPilot::Trajectories> sent_;
  Thrusts                                     last_{};
};

}  // namespace slung_load::lab
