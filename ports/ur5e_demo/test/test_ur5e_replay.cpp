// The McapReplay regression tests of the arm: fixtures/closed_loop.mcap is the closed loop recorded once
// (launch/record.sh: the controller, the plant, 8.9 s of the clock at 1 kHz, the arm through its first waypoints).
// Each test replays the recorded inputs of one node into the real node, with its real parameter file of config/, and
// compares what it sends with what the loop recorded:
//
//   the controller  gets /joint_states, one step for each, and must send the /joint_command that it sent;
//   the plant       gets /joint_command, one step for each, and must send the /joint_states that it sent.
//
// A change of Ruckig, KDL or MuJoCo, of the limits or of the model, shows here as a trajectory that is not the one
// recorded. A replay is deterministic: the second test runs each twice and the results are equal to the last bit.
// Across machines (another libm, another compiler) the trajectory can differ in the last digits, so the comparison
// with the recording has a tolerance of 1e-9 rad for the controller, which is plain arithmetic of Ruckig and KDL, and
// of 1e-6 rad for the plant, whose contacts-free dynamics are MuJoCo's.

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>
#include <hypha/testing.h>
#include <hypha/testing/mcap_replay.h>

#include "ur5e_demo/ur5e_control.h"
#include "ur5e_demo/ur5e_sim.h"

#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <string>
#include <vector>

namespace {

using hypha::testing::McapReplay;
using hypha::testing::Recorded;
using hypha::testing::StepHarness;
using JointState = sensor_msgs::JointState;

const hypha::Hz kRate = hypha::Hz(1000.0);

struct Replayed
{
    std::vector<JointState>  sent;
    std::vector<hypha::Time> at;
};

/// The controller on the recorded /joint_states: what it sent at each step.
Replayed replayController()
{
    hypha::testing::Bus                session("ur5e_control", UR5E_CONTROL_CONFIG);
    ur5e_demo::Ur5eControl     node;
    StepHarness                harness(node);
    McapReplay                 replay(UR5E_FIXTURE, kRate);
    replay.feed(node.joint_states);

    Replayed run;
    while (replay.stepDue()) {
        const hypha::CycleTime time = replay.next(harness);
        harness.step(node, time);
        for (const JointState& message : harness.sent(node.joint_command)) {
            run.sent.push_back(message);
            run.at.push_back(time.now);
        }
    }
    return run;
}

/// The plant on the recorded /joint_command: what it sent at each step.
Replayed replayPlant()
{
    hypha::testing::Bus           session("ur5e_sim", UR5E_SIM_CONFIG);
    ur5e_demo::Ur5eSim    node;
    StepHarness           harness(node);
    McapReplay            replay(UR5E_FIXTURE, kRate);
    replay.feed(node.joint_command);

    Replayed run;
    while (replay.stepDue()) {
        const hypha::CycleTime time = replay.next(harness);
        harness.step(node, time);
        for (const JointState& message : harness.sent(node.joint_states)) {
            run.sent.push_back(message);
            run.at.push_back(time.now);
        }
    }
    return run;
}

std::vector<Recorded<JointState>> recorded(const std::string& topic)
{
    McapReplay golden(UR5E_FIXTURE, kRate);
    return golden.read<JointState>(topic);
}

/// The largest difference of the positions or of the velocities of two messages.
double distance(const JointState& a, const JointState& b)
{
    double largest = 0.0;
    for (size_t i = 0; i < std::min(a.position.size(), b.position.size()); ++i) {
        largest = std::max(largest, std::abs(a.position[i] - b.position[i]));
    }
    for (size_t i = 0; i < std::min(a.velocity.size(), b.velocity.size()); ++i) {
        largest = std::max(largest, std::abs(a.velocity[i] - b.velocity[i]));
    }
    return largest;
}

TEST(Ur5eReplay, TheFixtureIsTheClosedLoopAtOneKilohertz)
{
    const auto states = recorded("/joint_states");
    const auto commands = recorded("/joint_command");
    ASSERT_GT(states.size(), 8000U);
    EXPECT_NEAR(static_cast<double>(states.size()), static_cast<double>(commands.size()), 2.0);
    for (size_t i = 1; i < states.size(); ++i) {
        ASSERT_EQ((states[i].logTime - states[i - 1].logTime).nanos(), 1'000'000) << "state " << i;
    }
}

TEST(Ur5eReplay, TheControllerSendsTheCommandsThatTheLoopRecorded)
{
    const Replayed  run = replayController();
    const auto golden = recorded("/joint_command");
    ASSERT_FALSE(golden.empty());
    // the recorder was stopped with the loop: the last state may have no recorded answer
    ASSERT_GE(run.sent.size(), golden.size());
    ASSERT_LE(run.sent.size() - golden.size(), 1U);

    double worst = 0.0;
    size_t worstAt = 0;
    for (size_t i = 0; i < golden.size(); ++i) {
        ASSERT_EQ(run.sent[i].name, golden[i].message.name) << "command " << i;
        const double gap = distance(run.sent[i], golden[i].message);
        if (gap > worst) {
            worst = gap;
            worstAt = i;
        }
    }
    EXPECT_LT(worst, 1e-9) << "the largest difference of a position or a velocity, at command " << worstAt;
}

TEST(Ur5eReplay, ThePlantSendsTheStatesThatTheLoopRecorded)
{
    const Replayed  run = replayPlant();
    const auto golden = recorded("/joint_states");
    ASSERT_FALSE(run.sent.empty());

    // The plant of the loop stepped before the first command, and a replay starts at it: the states are matched by
    // the time of the step that sent them, from the first step of the replay on.
    size_t matched = 0;
    double worst = 0.0;
    size_t g = 0;
    for (size_t i = 0; i < run.sent.size(); ++i) {
        while (g < golden.size() && golden[g].logTime < run.at[i]) {
            ++g;
        }
        if (g == golden.size()) {
            break;
        }
        ASSERT_EQ(golden[g].logTime, run.at[i]) << "no state of the loop at step " << i;
        worst = std::max(worst, distance(run.sent[i], golden[g].message));
        ++matched;
    }
    EXPECT_GE(matched, run.sent.size() - 1);
    EXPECT_LT(worst, 1e-6) << "the largest difference of a position or a velocity, over " << matched << " steps";
}

TEST(Ur5eReplay, EachNodeReplaysTheSameWayTwice)
{
    const Replayed c1 = replayController();
    const Replayed c2 = replayController();
    ASSERT_EQ(c1.sent.size(), c2.sent.size());
    for (size_t i = 0; i < c1.sent.size(); ++i) {
        ASSERT_EQ(c1.sent[i].position, c2.sent[i].position) << "command " << i;
        ASSERT_EQ(c1.sent[i].velocity, c2.sent[i].velocity) << "command " << i;
    }

    const Replayed p1 = replayPlant();
    const Replayed p2 = replayPlant();
    ASSERT_EQ(p1.sent.size(), p2.sent.size());
    for (size_t i = 0; i < p1.sent.size(); ++i) {
        ASSERT_EQ(p1.sent[i].position, p2.sent[i].position) << "state " << i;
        ASSERT_EQ(p1.sent[i].velocity, p2.sent[i].velocity) << "state " << i;
    }
}

}  // namespace
