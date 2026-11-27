// The time of one update of the FailsafeController in each modality and of one step of the host, measured in a
// loop on this machine (steady clock around each call). Not a test: build/mrs_controllers/controller_bench.

#include "controller_rig.h"

#include <hypha/testing.h>

#include <control_host/control_host.h>

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <vector>

namespace {

using Clock = std::chrono::steady_clock;
using mrs_uav_controllers::failsafe_controller::FailsafeController;
using mrs_uav_managers::ControlOutputModalities;

void report(const char *name, std::vector<double> &micros) {

  std::sort(micros.begin(), micros.end());
  std::printf("%-46s n %zu  median %.2f us  p99 %.2f us  worst %.2f us\n", name, micros.size(), micros[micros.size() / 2],
              micros[micros.size() * 99 / 100], micros.back());
}

template <typename Call>
double timed(Call &&call) {

  const auto begin = Clock::now();
  call();
  return std::chrono::duration<double, std::micro>(Clock::now() - begin).count();
}

void controller(const char *name, bool ControlOutputModalities::*modality) {

  constexpr int kSteps = 200000;

  ControlOutputModalities modalities;
  modalities.*modality = true;

  FailsafeController controller(rig::failsafeConfig(), rig::context(modalities));
  controller.setConstraints(rig::rateLimits(20, 20, 10));
  rig::Stepper<FailsafeController> stepper(controller);
  stepper.activate(rig::lastOutput(), rig::orientation(0, 0, 0.5));

  const mrs_msgs::UavState state = rig::stateOf(0.2, -0.1, 0.4);

  std::vector<double> micros;
  for (int i = 0; i < kSteps; i++) {
    micros.push_back(timed([&] { stepper.active(state); }));
  }
  report(name, micros);
}

}  // namespace

int main() {

  controller("FailsafeController::updateActive, attitude_rate", &ControlOutputModalities::attitude_rate);
  controller("FailsafeController::updateActive, attitude", &ControlOutputModalities::attitude);
  controller("FailsafeController::updateActive, control_group", &ControlOutputModalities::control_group);
  controller("FailsafeController::updateActive, actuators", &ControlOutputModalities::actuators);
  controller("FailsafeController::updateActive, velocity_hdg", &ControlOutputModalities::velocity_hdg);

  {
    constexpr int kSteps = 200000;

    hypha::ConfigContext        configuration(CONTROL_HOST_CONFIG);
    control_host::ControlHost   host;
    hypha::testing::StepHarness harness(host);
    const mrs_msgs::UavState    state = rig::stateOf(0.2, -0.1, 0.4);

    const auto step = [&](int i) {
      const hypha::CycleTime time = rig::stepAt(rig::kStart + int64_t(i) * rig::kPeriod);
      harness.deliver(host.uav_state, {state}, time.now);
      harness.step(host, time);
    };

    step(0);
    harness.set(host.tracker_cmd, rig::trackerCommand());
    harness.set(host.hw_api_orientation, rig::orientation(0, 0, 0.5));
    harness.set(host.switch_controller, std::vector<std_msgs::String>{{"FailsafeController"}});
    step(1);

    std::vector<double> micros;
    for (int i = 2; i < kSteps; i++) {
      micros.push_back(timed([&] { step(i); }));
    }
    report("ControlHost::step (harness, 1 cmd, 1 status)", micros);
  }

  return 0;
}
