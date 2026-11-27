// The entry of the Controller base class that runs the loop of a plugin: the loop (the body of upstream's
// ROS timer) runs before the update, once for each period that has passed, in both updates and also
// while the controller is inactive. The Ticker itself is the one of the tracker port, unchanged.

#include "controller_rig.h"

#include <mrs_uav_managers/controller.h>

#include <gtest/gtest.h>

#include <string>
#include <vector>

namespace {

using mrs_uav_managers::ControlOutput;
using mrs_uav_managers::Controller;
using mrs_uav_managers::Result;
using mrs_uav_managers::StepContext;

/// A controller that writes down what is called, with a loop of 10 ms or none.
class Recorder : public Controller {
public:
  Recorder() = default;
  explicit Recorder(hypha::Duration loop_period) : Controller(loop_period) {
  }

  Result activate(const ControlOutput &, const StepContext &) override {
    return {true, "activated"};
  }
  void deactivate() override {
  }
  mrs_msgs::ControllerStatus getStatus() const override {
    return {};
  }

  std::vector<std::string> calls;

protected:
  void onUpdateInactive(const mrs_msgs::UavState &, const std::optional<mrs_msgs::TrackerCommand> &, const StepContext &) override {
    calls.push_back("inactive");
  }
  ControlOutput onUpdateActive(const mrs_msgs::UavState &, const mrs_msgs::TrackerCommand &, const StepContext &) override {
    calls.push_back("active");
    return {};
  }
  void onLoop() override {
    calls.push_back("loop");
  }
};

StepContext at(int64_t millis) {
  return StepContext{rig::stepAt(millis * 1'000'000), {}};
}

const mrs_msgs::UavState        kState;
const mrs_msgs::TrackerCommand  kCommand;

TEST(ControllerBase, TheLoopRunsBeforeTheUpdateOnceForEachPeriod) {

  Recorder controller(hypha::Duration::fromMillis(10));

  controller.updateActive(kState, kCommand, at(1000));  // the first call anchors the loop
  controller.updateActive(kState, kCommand, at(1010));
  controller.updateActive(kState, kCommand, at(1035));  // a late step: two periods passed, at 1020 and 1030

  EXPECT_EQ(controller.calls, (std::vector<std::string>{"active", "loop", "active", "loop", "loop", "active"}));
}

TEST(ControllerBase, TheLoopRunsInTheInactiveUpdateToo) {

  Recorder controller(hypha::Duration::fromMillis(10));

  controller.updateInactive(kState, std::nullopt, at(1000));
  controller.updateInactive(kState, kCommand, at(1010));

  EXPECT_EQ(controller.calls, (std::vector<std::string>{"inactive", "loop", "inactive"}));
}

TEST(ControllerBase, AControllerWithoutALoopIsOnlyUpdated) {

  Recorder controller;

  controller.updateInactive(kState, std::nullopt, at(0));
  controller.updateActive(kState, kCommand, at(100));

  EXPECT_EQ(controller.calls, (std::vector<std::string>{"inactive", "active"}));
}

TEST(ControllerBase, ATimeThatWentBackThrowsInBothUpdatesAndRunsNothing) {

  Recorder controller(hypha::Duration::fromMillis(10));

  controller.updateActive(kState, kCommand, at(1000));
  controller.calls.clear();

  EXPECT_THROW(controller.updateActive(kState, kCommand, at(999)), std::logic_error);
  EXPECT_THROW(controller.updateInactive(kState, kCommand, at(999)), std::logic_error);
  EXPECT_TRUE(controller.calls.empty());
}

TEST(ControllerBase, ASecondUpdateAtTheSameTimeIsNotAnError) {

  Recorder controller(hypha::Duration::fromMillis(10));

  controller.updateInactive(kState, std::nullopt, at(1000));
  EXPECT_NO_THROW(controller.updateActive(kState, kCommand, at(1000)));
}

TEST(ControllerBase, TheCommandsAControllerDoesNotImplementAnswerNotImplemented) {

  Recorder controller;

  const Result result = controller.setConstraints(mrs_msgs::DynamicsConstraints{});

  EXPECT_FALSE(result.success);
  EXPECT_EQ(result.message, "setConstraints() is not implemented by this controller");

  controller.switchOdometrySource(kState);  // nothing to do in a controller that keeps no state of the old frame
  controller.resetDisturbanceEstimators();
}

}  // namespace
