// The checks of a DiagnosticUpdater in `~/state` (#121): the bridge from the companion to
// hypha::Check. The rules of a check (its levels, its freshness, the bounds) are decided in
// hypha_node (node_state.rs, node_checks/tests.rs). No check changes the state of a node: what a
// supervisor makes of the checks is judged().

#include "hypha/application_node.h"
#include "hypha/companions/node_state.h"
#include "hypha/cycle_node.h"
#include "hypha/diagnostic_functions.h"
#include "hypha/diagnostic_updater.h"
#include "hypha/hypha.h"
#include "hypha/publisher.h"
#include "hypha/testing.h"
#include <hypha_msgs/NodeState.h>

#include "diagnostic_fixtures.h"
#include "test_support.h"

#include <diagnostic_msgs/DiagnosticArray.h>
#include <gtest/gtest.h>

#include <atomic>
#include <expected>
#include <stdexcept>
#include <string>
#include <vector>

namespace {

using diagnostic_msgs::DiagnosticArray;
using diagnostic_msgs::DiagnosticStatus;
using diagnostic_test::at;
using diagnostic_test::Collect;
using diagnostic_test::Driver;
using hypha::DiagnosticStatusWrapper;
using hypha::DiagnosticUpdater;
using hypha::companions::judged;
using hypha::Time;

}  // namespace

// The same named checks reach `~/state` of the node: the application declares a check once.
namespace {

hypha_msgs::NodeState stateNow()
{
    const std::expected<hypha_msgs::NodeState, hypha::Status> state = hypha::nodeState();
    EXPECT_TRUE(state.has_value());
    return state.value_or(hypha_msgs::NodeState{});
}

const hypha_msgs::NodeCheck* checkNamed(const hypha_msgs::NodeState& state, const std::string& name)
{
    for (const hypha_msgs::NodeCheck& check : state.checks) {
        if (check.name == name) {
            return &check;
        }
    }
    return nullptr;
}

/// The state of a driver whose device is, or is not, there.
struct Device
{
    bool present{false};

    void diagnose(DiagnosticStatusWrapper& status) const
    {
        if (this->present) {
            status.summary(DiagnosticStatus::OK, "connected");
        } else {
            status.summary(DiagnosticStatus::ERROR, "serial port absent");
        }
    }
};

}  // namespace

TEST(DiagnosticUpdaterState, ACheckThatThrowsSetsNothingOrReportsStaleIsNotReady)
{
    hypha::Node       node("checks_fault_state");
    hypha::setState(hypha::ready());
    DiagnosticUpdater updater;
    updater.add("Throws", [](DiagnosticStatusWrapper&) {
        throw std::runtime_error("boom");
    });
    updater.add("Silent", [](DiagnosticStatusWrapper&) {
    });
    updater.add("Stale", [](DiagnosticStatusWrapper& status) {
        status.summary(DiagnosticStatus::STALE, "no fix for 5 s");
    });
    updater.forceUpdate(at(1.0));

    const hypha_msgs::NodeState state = stateNow();
    EXPECT_EQ(judged(state), hypha_msgs::NodeState::DEGRADED);
    ASSERT_EQ(state.checks.size(), 3U);
    EXPECT_EQ(state.checks[0].level, hypha_msgs::NodeCheck::ERROR);
    EXPECT_EQ(state.checks[0].message, "Exception in diagnostic task: boom");
    EXPECT_EQ(state.checks[1].level, hypha_msgs::NodeCheck::ERROR);
    EXPECT_EQ(state.checks[1].message, "No message was set");
    // STALE is the framework's verdict on a check: a task that reports it is an error
    EXPECT_EQ(state.checks[2].level, hypha_msgs::NodeCheck::ERROR);
    EXPECT_EQ(state.checks[2].message, "no fix for 5 s");
}

TEST(DiagnosticUpdaterState, TheSameChecksLeaveOnDiagnosticsWithTheNodeNameAndOnState)
{
    hypha::Node       node("checks_both");
    hypha::setState(hypha::ready());
    Collect           sink;
    Device            device;
    DiagnosticUpdater updater{sink};
    updater.add("Device", [&device](DiagnosticStatusWrapper& status) {
        device.diagnose(status);
    });
    updater.forceUpdate(at(1.0));

    ASSERT_EQ(sink.sent.size(), 1U);
    ASSERT_EQ(sink.sent[0].status.size(), 1U);
    EXPECT_EQ(sink.sent[0].status[0].name, "checks_both: Device");
    const hypha_msgs::NodeState state = stateNow();
    EXPECT_EQ(judged(state), hypha_msgs::NodeState::DEGRADED);
    ASSERT_EQ(state.checks.size(), 1U);
    EXPECT_EQ(state.checks[0].message, sink.sent[0].status[0].message);

    updater.broadcast(DiagnosticStatus::WARN, "starting", at(2.0));
    EXPECT_EQ(judged(stateNow()), hypha_msgs::NodeState::READY) << "a broadcast is a report";
    EXPECT_EQ(stateNow().checks.at(0).level, hypha_msgs::NodeCheck::WARN);
}

TEST(DiagnosticUpdaterState, TheChecksOfAGoneUpdaterAreStale)
{
    hypha::Node node("checks_removal");
    hypha::setState(hypha::ready());
    {
        DiagnosticUpdater updater;
        updater.add("A", [](DiagnosticStatusWrapper& status) {
            status.summary(DiagnosticStatus::OK, "a");
        });
        updater.forceUpdate(at(1.0));
        EXPECT_EQ(judged(stateNow()), hypha_msgs::NodeState::READY);
    }
    const hypha_msgs::NodeState state = stateNow();
    ASSERT_EQ(state.checks.size(), 1U);
    EXPECT_EQ(state.checks[0].level, hypha_msgs::NodeCheck::STALE);
    EXPECT_EQ(judged(state), hypha_msgs::NodeState::DEGRADED);
}

// A check name is one per node: tasks of one updater get a number, a second updater is refused.
TEST(DiagnosticUpdaterState, TasksOfOneNameAreNumberedAndASecondUpdaterIsRefused)
{
    hypha::Node       node("checks_names");
    hypha::setState(hypha::ready());
    DiagnosticUpdater first;
    DiagnosticUpdater second;
    const auto        fine = [](DiagnosticStatusWrapper& status) {
        status.summary(DiagnosticStatus::OK, "b");
    };
    first.add("Joint 1", fine);
    first.add("joint_1", fine);
    second.add("Joint 1", fine);
    first.forceUpdate(at(1.0));

    const hypha_msgs::NodeState state = stateNow();
    ASSERT_EQ(state.checks.size(), 2U);
    EXPECT_EQ(state.checks[0].name, "diagnostics/joint_1");
    EXPECT_EQ(state.checks[1].name, "diagnostics/joint_1_2");
    EXPECT_THROW(second.forceUpdate(at(1.0)), std::runtime_error);
}

TEST(DiagnosticUpdaterState, ARefusedReportThrowsAndTheArrayStillLeaves)
{
    hypha::Node       node("checks_refused");
    hypha::setState(hypha::ready());
    Collect           sink;
    DiagnosticUpdater updater{sink};
    for (int index = 0; index < 65; ++index) {
        updater.add("check " + std::to_string(index), [](DiagnosticStatusWrapper& status) {
            status.summary(DiagnosticStatus::OK, "ok");
        });
    }

    EXPECT_THROW(updater.forceUpdate(at(1.0)), std::runtime_error);

    ASSERT_EQ(sink.sent.size(), 1U);
    EXPECT_EQ(sink.sent[0].status.size(), 65U);
    EXPECT_EQ(judged(stateNow()), hypha_msgs::NodeState::WAITING) << "no check of a refused report is set";
}

// What a ported driver writes: its step calls update(), and `~/state` carries the result.
TEST(DiagnosticUpdaterState, ADriverWhoseDeviceIsAbsentIsDegradedOnTheBus)
{
    hypha::Node node("checks_driver");
    hypha::setState(hypha::ready());
    Driver      driver;
    driver.connected = false;
    hypha::testing::StepHarness harness{driver};
    // on the clock of the node, which judges how old a check is
    const Time now = hypha::now();
    harness.step(driver, hypha::CycleTime{.now = now - hypha::Duration::fromSeconds(1.0)});
    harness.step(driver, hypha::CycleTime{.now = now});

    const hypha_msgs::NodeState state = stateNow();
    EXPECT_EQ(judged(state), hypha_msgs::NodeState::DEGRADED);
    const hypha_msgs::NodeCheck* connection = checkNamed(state, "diagnostics/connection");
    ASSERT_NE(connection, nullptr);
    EXPECT_EQ(connection->message, "device absent");
}

namespace {

// The ApplicationNode example of docs/cpp-api.md section 2.5, as written there.
class ArenaCamera final : public hypha::ApplicationNode
{
  public:
    ArenaCamera()
    {
        updater_.add("Device", this, &ArenaCamera::diagnoseDevice);
    }

    void setup(hypha::Node& node) override
    {
        // The timer is the period; its task runs on the run thread.
        timer_ = node.timer(hypha::Duration::fromSeconds(1.0), [this] {
            updater_.forceUpdate();
        });
    }

    void started(hypha::Node&) override
    {
        updater_.forceUpdate();  // the first row at once, not after a period
    }

    std::atomic<bool> connected_{false};

  private:
    // Reads what the worker publishes; never waits for the device.
    void diagnoseDevice(hypha::DiagnosticStatusWrapper& status)
    {
        if (connected_) {
            status.summary(diagnostic_msgs::DiagnosticStatus::OK, "camera connected");
        } else {
            status.summary(diagnostic_msgs::DiagnosticStatus::ERROR, "camera absent");
        }
        status.add("grabs without image", noImage_.load());
    }

    hypha::DiagnosticUpdater updater_;
    hypha::Timer             timer_;
    std::atomic<uint64_t>    noImage_{0};
};

}  // namespace

TEST(DiagnosticUpdaterState, TheDocumentedApplicationExampleReportsTheAbsentCamera)
{
    hypha::Node node("doc_camera");
    ArenaCamera camera;
    camera.setup(node);
    camera.started(node);

    const hypha_msgs::NodeState state = stateNow();
    EXPECT_EQ(judged(state), hypha_msgs::NodeState::DEGRADED);
    ASSERT_EQ(state.checks.size(), 1U);
    EXPECT_EQ(state.checks[0].name, "diagnostics/device");
    EXPECT_EQ(state.checks[0].description, "Device");
    EXPECT_EQ(state.checks[0].message, "camera absent");
}
