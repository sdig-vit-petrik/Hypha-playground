#pragma once

/// @file
/// WholeLaw (inc/slung_load/whole_law.h) on the bench. Fly it with ESTIMATOR=joint: it needs what that filter learns.

#include "designs.h"
#include "law.h"

#include "slung_load/whole_law.h"

#include <optional>
#include <stdexcept>

namespace slung_load::lab {

class Whole : public Law
{
public:
  void begin(const Vehicle& vehicle, const Plan& plan, double start) override
  {
    start_ = start;
    law_.emplace(vehicle);
    law_->fly(designsFor(vehicle, plan), start);
  }

  Thrusts step(const Sight& sight) override
  {
    if (!sight.learnt) {
      throw std::runtime_error("whole: fly it with ESTIMATOR=joint");
    }
    whole::Seen seen{sight.time, sight.formation_time, sight.formation, sight.outside, *sight.learnt, {}, std::array<whole::Itself, 4>{}};
    for (int i = 0; i < 4; ++i) {
      const auto itself = [](const Aircraft& a) { return whole::Itself{a.state.attitude, a.state.rate, a.felt.rotor_speeds}; };
      seen.heard[i] = itself(sight.heard[i]), (*seen.own)[i] = itself(sight.own[i]);
    }
    return law_->step(seen, sight.time > start_);
  }

  const whole::WholeLaw& law() const { return *law_; }

private:
  std::optional<whole::WholeLaw> law_;
  double                         start_{0};
};

}  // namespace slung_load::lab
