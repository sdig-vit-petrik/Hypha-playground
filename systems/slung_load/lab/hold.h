#pragma once

/// @file
/// Hold: nobody looks at the load. Each aircraft flies its own part of the plan, with the controller of main.

#include "../test/flight.h"
#include "law.h"

namespace slung_load::lab {

class Hold final : public Law
{
public:
  void begin(const Vehicle& vehicle, const Plan& plan, double start) override
  {
    controllers_.assign(4, UavController(vehicle, test::kGains));
    for (int i = 0; i < 4; ++i) {
      controllers_[i].follow(ownPath(vehicle, plan, start, i));
    }
  }
  Thrusts step(const Sight& sight) override
  {
    if (k_++ % 2 == 0) {
      for (int i = 0; i < 4; ++i) {
        const Aircraft& a = sight.own[i];
        last_[i] = controllers_[i].step(sight.time, a.state, a.tension, a.felt).value_or(last_[i]);
      }
    }
    return last_;
  }

private:
  std::vector<UavController> controllers_;
  Thrusts                    last_{};
  long                       k_{0};
};

}  // namespace slung_load::lab
