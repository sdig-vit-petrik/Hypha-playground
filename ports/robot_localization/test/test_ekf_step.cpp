// The step of RosEkf without a bus: the verdict of each input (usable, stale, never arrived), the order
// of the stamps, the 2D mode, set_pose, the transform output, the matrices of the parameter file and the
// configurations that stop the start. The parameter file is test/ekf_localization_node_test.toml; a test
// that needs another value writes a file that includes it.

#include "ekf_step_fixture.h"

#include <hypha/hypha.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <string>

namespace {

using namespace ekf_test;

/// A parameter file that includes the test's own and adds @p lines, for the duration of one fixture.
class ParameterFile
{
  public:
    explicit ParameterFile(const std::string& lines)
        : path_(std::filesystem::path(::testing::TempDir())
                / (std::string("ekf_step_") + ::testing::UnitTest::GetInstance()->current_test_info()->name() + ".toml"))
    {
        std::ofstream file(this->path_);
        // The key include is a top-level key: it comes before the first table.
        file << "include = [\"" << EKF_TEST_CONFIG << "\"]\n" << lines;
    }

    ~ParameterFile()
    {
        std::filesystem::remove(this->path_);
    }

    std::string path() const
    {
        return this->path_.string();
    }

  private:
    std::filesystem::path path_;
};

/// RosEkf with its filter in reach, as test_ekf.cpp of upstream reaches it.
class EkfAccess : public RosEkf
{
  public:
    RobotLocalization::Ekf& filter()
    {
        return this->filter_;
    }
};

geometry_msgs::PoseWithCovarianceStamped poseAt(int64_t stamp, double x, double y, double z)
{
    geometry_msgs::PoseWithCovarianceStamped pose;
    pose.header.stamp = stampAt(stamp);
    pose.header.frame_id = "odom";
    pose.pose.pose.position.x = x;
    pose.pose.pose.position.y = y;
    pose.pose.pose.position.z = z;
    pose.pose.pose.orientation.w = 1;
    for (size_t ind = 0; ind < 36; ind += 7) {
        pose.pose.covariance[ind] = 1e-6;
    }
    return pose;
}

nav_msgs::Odometry odomAt(int64_t stamp, double vx)
{
    nav_msgs::Odometry odom;
    odom.header.stamp = stampAt(stamp);
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    odom.pose.pose.orientation.w = 1;
    odom.twist.twist.linear.x = vx;
    for (size_t ind = 0; ind < 36; ind += 7) {
        odom.twist.covariance[ind] = 1e-6;
    }
    return odom;
}

class RosEkfStep : public ::testing::Test
{
  protected:
    EkfRig rig{EKF_TEST_CONFIG};
};

}  // namespace

// ---- the verdict of each input (guide section 9)

TEST_F(RosEkfStep, AUsableInputIsFusedAndTheStateIsSent)
{
    this->rig.harness->deliver(
        this->rig.node->pose_inputs[0].port, {poseAt(kStart, 3.0, 0.0, 2.0)}, timeAt(kStart));
    this->rig.stepOnce();
    EXPECT_EQ(this->rig.node->pose_inputs[0].port.verdict(), hypha::InputVerdict::Usable);
    ASSERT_EQ(this->rig.sentCount, 1U);
    EXPECT_NEAR(this->rig.filtered.pose.pose.position.x, 3.0, 1e-6);
    EXPECT_NEAR(this->rig.filtered.pose.pose.position.z, 2.0, 1e-6);
    EXPECT_EQ(this->rig.filtered.header.frame_id, "odom");
    EXPECT_EQ(this->rig.filtered.child_frame_id, "base_link");
}

// ---- the diagnostics (print_diagnostics: the rate of odometry/filtered)

TEST_F(RosEkfStep, TheRateOfTheFilteredStateIsADiagnosticOnceASecond)
{
    this->rig.publish(this->rig.node->pose_inputs[0].port, kStepPeriod,
                      [](int64_t stamp) { return poseAt(stamp, 1.0, 0.0, 0.0); });
    std::vector<diagnostic_msgs::DiagnosticArray> arrays;
    for (int i = 0; i < 33; ++i) {  // 1.07 s at 30 Hz: the first array leaves one period after the first step
        this->rig.stepOnce();
        const std::vector<diagnostic_msgs::DiagnosticArray>& sent = this->rig.harness->sent(this->rig.node->diagnostics);
        arrays.insert(arrays.end(), sent.begin(), sent.end());
    }
    ASSERT_EQ(arrays.size(), 1U);
    const std::vector<diagnostic_msgs::DiagnosticStatus>& status = arrays.front().status;
    const auto rate = std::ranges::find_if(status, [](const diagnostic_msgs::DiagnosticStatus& one) {
        return one.name.find("odometry/filtered") != std::string::npos;
    });
    ASSERT_NE(rate, status.end());
    EXPECT_EQ(rate->level, diagnostic_msgs::DiagnosticStatus::OK) << rate->message;  // 30 Hz within 28 and 32
    EXPECT_EQ(rate->hardware_id, "none");
}

TEST_F(RosEkfStep, EveryInputThatNeverArrivedSendsNothing)
{
    this->rig.harness->setNeverArrived(this->rig.node->odom_inputs[0].port);
    this->rig.harness->setNeverArrived(this->rig.node->imu_inputs[0].port);
    this->rig.harness->setNeverArrived(this->rig.node->pose_inputs[0].port);
    this->rig.harness->setNeverArrived(this->rig.node->twist_inputs[0].port);
    this->rig.run(10 * kStepPeriod);
    EXPECT_EQ(this->rig.sentCount, 0U);
    EXPECT_EQ(this->rig.node->odom_inputs[0].port.verdict(), hypha::InputVerdict::NeverArrived);
    EXPECT_EQ(this->rig.node->imu_inputs[0].port.verdict(), hypha::InputVerdict::NeverArrived);
    EXPECT_EQ(this->rig.node->pose_inputs[0].port.verdict(), hypha::InputVerdict::NeverArrived);
    EXPECT_EQ(this->rig.node->twist_inputs[0].port.verdict(), hypha::InputVerdict::NeverArrived);
}

TEST_F(RosEkfStep, AStaleInputGivesNoSampleAndTheFilterPredictsForward)
{
    // The velocity of odom2 carries the state forward by itself once the input is silent: the
    // filter's own sensor_timeout rule (0.1 s) predicts, as upstream does.
    nav_msgs::Odometry odom = odomAt(kStart, 5.0);
    this->rig.harness->deliver(this->rig.node->odom_inputs[2].port, {odom}, timeAt(kStart));
    this->rig.stepOnce();
    EXPECT_EQ(this->rig.node->odom_inputs[2].port.verdict(), hypha::InputVerdict::Usable);
    const double xAtTheSample = this->rig.filtered.pose.pose.position.x;
    const size_t sentAtTheSample = this->rig.sentCount;

    // Silent for longer than silence_ms: stale, and the samples are not given again.
    this->rig.run(kSilenceLimit + 2 * kStepPeriod);
    EXPECT_EQ(this->rig.node->odom_inputs[2].port.verdict(), hypha::InputVerdict::Stale);
    EXPECT_TRUE(this->rig.node->odom_inputs[2].port.samples().empty());
    EXPECT_GT(this->rig.sentCount, sentAtTheSample);
    EXPECT_GT(this->rig.filtered.pose.pose.position.x, xAtTheSample + 0.5);
}

TEST_F(RosEkfStep, AStaleInputDoesNotStopTheOthers)
{
    this->rig.harness->setStale(this->rig.node->odom_inputs[0].port);
    this->rig.harness->deliver(
        this->rig.node->pose_inputs[0].port, {poseAt(kStart, 1.0, 0.0, 0.0)}, timeAt(kStart));
    this->rig.stepOnce();
    EXPECT_EQ(this->rig.node->odom_inputs[0].port.verdict(), hypha::InputVerdict::Stale);
    EXPECT_EQ(this->rig.node->pose_inputs[0].port.verdict(), hypha::InputVerdict::Usable);
    EXPECT_NEAR(this->rig.filtered.pose.pose.position.x, 1.0, 1e-6);
}

TEST_F(RosEkfStep, ASampleOfAnInputAtTheLimitIsUsableAndOnePastItIsStale)
{
    this->rig.harness->deliver(
        this->rig.node->pose_inputs[0].port, {poseAt(kStart, 1.0, 0.0, 0.0)}, timeAt(kStart));
    this->rig.harness->step(*this->rig.node, stepAt(kStart + kSilenceLimit));
    EXPECT_EQ(this->rig.node->pose_inputs[0].port.verdict(), hypha::InputVerdict::Usable);
    this->rig.harness->step(*this->rig.node, stepAt(kStart + kSilenceLimit + kMilli));
    EXPECT_EQ(this->rig.node->pose_inputs[0].port.verdict(), hypha::InputVerdict::Stale);
}

// ---- the order of the stamps

TEST_F(RosEkfStep, ASampleOlderThanThePreviousOneOfTheSameInputIsDropped)
{
    // Oldest first as the port gives them, but the second is older than the first: upstream
    // ignores it (lastMessageTimes_), and the state keeps the first.
    this->rig.harness->deliver(this->rig.node->pose_inputs[0].port,
                               {poseAt(kStart + 10 * kMilli, 1.0, 0.0, 0.0), poseAt(kStart + 5 * kMilli, 9.0, 0.0, 0.0)},
                               timeAt(kStart + 10 * kMilli));
    this->rig.harness->step(*this->rig.node, stepAt(kStart + 20 * kMilli));
    const std::vector<nav_msgs::Odometry>& sent = this->rig.harness->sent(this->rig.node->odometry_filtered);
    ASSERT_EQ(sent.size(), 1U);
    EXPECT_NEAR(sent.front().pose.pose.position.x, 1.0, 1e-6);
}

TEST_F(RosEkfStep, ASampleOlderThanTheStateFromAnotherInputIsCorrectedWithoutMovingTheStateBack)
{
    // The filter's state is at the stamp of pose0's sample. A sample of odom0 stamped before it
    // corrects the state, as FilterBase::processMeasurement does without smoothing: it predicts
    // only forward in time, so the time of the state stays.
    this->rig.harness->deliver(
        this->rig.node->pose_inputs[0].port, {poseAt(kStart + 100 * kMilli, 1.0, 0.0, 0.0)}, timeAt(kStart + 100 * kMilli));
    this->rig.harness->step(*this->rig.node, stepAt(kStart + 110 * kMilli));
    const hypha_msgs::RosTime stateStamp = this->rig.harness->sent(this->rig.node->odometry_filtered).front().header.stamp;
    EXPECT_EQ(stateStamp, stampAt(kStart + 100 * kMilli));

    nav_msgs::Odometry older = odomAt(kStart + 50 * kMilli, 0.0);
    older.pose.pose.position.x = 3.0;
    for (size_t ind = 0; ind < 36; ind += 7) {
        older.pose.covariance[ind] = 1e-6;
    }
    this->rig.harness->deliver(this->rig.node->odom_inputs[0].port, {older}, timeAt(kStart + 120 * kMilli));
    this->rig.harness->step(*this->rig.node, stepAt(kStart + 130 * kMilli));
    const std::vector<nav_msgs::Odometry>& sent = this->rig.harness->sent(this->rig.node->odometry_filtered);
    // The stamp of the state did not move back, so the corrected state is not sent again
    // (permit_corrected_publication is false): upstream's rule for a state published once.
    EXPECT_TRUE(sent.empty());
}

TEST_F(RosEkfStep, ASampleStampedAfterTheStepWaitsForALaterStep)
{
    this->rig.harness->deliver(this->rig.node->pose_inputs[0].port,
                               {poseAt(kStart + 500 * kMilli, 1.0, 0.0, 0.0)}, timeAt(kStart));
    this->rig.harness->step(*this->rig.node, stepAt(kStart + 10 * kMilli));
    EXPECT_TRUE(this->rig.harness->sent(this->rig.node->odometry_filtered).empty());
    this->rig.harness->step(*this->rig.node, stepAt(kStart + 400 * kMilli));
    EXPECT_TRUE(this->rig.harness->sent(this->rig.node->odometry_filtered).empty());
    this->rig.harness->step(*this->rig.node, stepAt(kStart + 500 * kMilli));
    ASSERT_EQ(this->rig.harness->sent(this->rig.node->odometry_filtered).size(), 1U);
    EXPECT_NEAR(this->rig.harness->sent(this->rig.node->odometry_filtered).front().pose.pose.position.x, 1.0, 1e-6);
}

TEST_F(RosEkfStep, ASampleWhoseStampIsNoTimeIsDropped)
{
    geometry_msgs::PoseWithCovarianceStamped broken = poseAt(kStart, 1.0, 0.0, 0.0);
    broken.header.stamp.nsecs = 1'000'000'000U;
    this->rig.harness->deliver(this->rig.node->pose_inputs[0].port, {broken}, timeAt(kStart));
    this->rig.harness->step(*this->rig.node, stepAt(kStart + 10 * kMilli));
    EXPECT_TRUE(this->rig.harness->sent(this->rig.node->odometry_filtered).empty());
}

// ---- 2D mode, set_pose, the transform and the parameter file

TEST_F(RosEkfStep, TheStateIsSentOnceForAStamp)
{
    this->rig.harness->deliver(
        this->rig.node->pose_inputs[0].port, {poseAt(kStart, 3.0, 0.0, 2.0)}, timeAt(kStart));
    this->rig.stepOnce();
    // No new measurement and the sensor_timeout (0.1 s) not passed: the stamp of the state is
    // the one published, so it is not sent again.
    this->rig.stepOnce();
    EXPECT_TRUE(this->rig.harness->sent(this->rig.node->odometry_filtered).empty());
}

TEST_F(RosEkfStep, SetPoseMovesTheState)
{
    this->rig.initializeAtOrigin();
    geometry_msgs::PoseWithCovarianceStamped pose = poseAt(this->rig.clock, 5.0, 6.0, 7.0);
    this->rig.harness->deliver(this->rig.node->set_pose, {pose}, timeAt(this->rig.clock));
    this->rig.stepOnce();
    this->rig.stepOnce();
    EXPECT_NEAR(this->rig.filtered.pose.pose.position.x, 5.0, 0.01);
    EXPECT_NEAR(this->rig.filtered.pose.pose.position.y, 6.0, 0.01);
    EXPECT_NEAR(this->rig.filtered.pose.pose.position.z, 7.0, 0.01);
}

TEST_F(RosEkfStep, AMeasurementOlderThanSetPoseIsIgnored)
{
    this->rig.initializeAtOrigin();
    const int64_t setAt = this->rig.clock;
    this->rig.harness->deliver(this->rig.node->set_pose, {poseAt(setAt, 5.0, 0.0, 0.0)}, timeAt(setAt));
    this->rig.harness->deliver(
        this->rig.node->pose_inputs[0].port, {poseAt(setAt - 10 * kMilli, -50.0, 0.0, 0.0)}, timeAt(setAt));
    this->rig.stepOnce();
    this->rig.stepOnce();
    EXPECT_NEAR(this->rig.filtered.pose.pose.position.x, 5.0, 0.01);
}

TEST(RosEkfParameters, TheMatricesAndTheInitialStateComeFromTheParameterFile)
{
    ParameterFile file("sensor_timeout = 0.25\ninitial_state = [1.0, 2.0, 3.0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]\n");
    hypha::ConfigContext configuration(file.path().c_str());
    ASSERT_TRUE(hypha::enableSimTime(timeAt(kStart)));
    {
        EkfAccess ekf;
        EXPECT_DOUBLE_EQ(ekf.filter().getSensorTimeout(), 0.25);
        EXPECT_DOUBLE_EQ(ekf.filter().getState()(0), 1.0);
        EXPECT_DOUBLE_EQ(ekf.filter().getState()(2), 3.0);
        EXPECT_DOUBLE_EQ(ekf.filter().getProcessNoiseCovariance()(2, 2), 0.4);
        EXPECT_DOUBLE_EQ(ekf.filter().getProcessNoiseCovariance()(0, 1), 0.0);
        EXPECT_DOUBLE_EQ(ekf.filter().getProcessNoiseCovariance()(14, 14), 0.01);
    }
    EXPECT_TRUE(hypha::disableSimTime());
}

TEST(RosEkfParameters, TheInitialEstimateCovarianceStaysForTheVariablesNoSensorMeasures)
{
    std::string rows;
    for (int i = 0; i < 15; ++i) {
        for (int j = 0; j < 15; ++j) {
            rows += (i == j ? "5.0, " : "0, ");
        }
    }
    ParameterFile file("initial_estimate_covariance = [" + rows + "]\n");
    EkfRig rig(file.path().c_str());
    rig.harness->deliver(rig.node->pose_inputs[0].port, {poseAt(kStart, 3.0, 0.0, 2.0)}, timeAt(kStart));
    rig.stepOnce();
    ASSERT_EQ(rig.sentCount, 1U);
    // y is not measured by pose0 (config: x and z): its covariance is the initial one.
    EXPECT_NEAR(rig.filtered.pose.covariance[7], 5.0, 0.5);
    EXPECT_LT(rig.filtered.pose.covariance[0], 1e-3);
}

TEST(RosEkfParameters, TwoDModeKeepsTheStateInThePlane)
{
    ParameterFile file("two_d_mode = true\n");
    EkfRig rig(file.path().c_str());
    // pose0 measures x and z, imu0 the orientation: z, roll and pitch stay zero in 2D mode. The
    // orientation comes first, as the filter takes its first state from the first measurement.
    rig.harness->deliver(rig.node->pose_inputs[0].port, {poseAt(kStart + kMilli, 3.0, 0.0, 2.0)}, timeAt(kStart));
    sensor_msgs::Imu imu;
    imu.header.stamp = stampAt(kStart);
    imu.header.frame_id = "base_link";
    imu.orientation = quaternionOf(0.5, -0.4, 0.3);
    for (size_t ind = 0; ind < 9; ind += 4) {
        imu.orientation_covariance[ind] = 1e-6;
    }
    rig.harness->deliver(rig.node->imu_inputs[0].port, {imu}, timeAt(kStart));
    rig.run(2 * kStepPeriod);
    ASSERT_EQ(rig.sentCount, 2U);
    // The initial covariance is tiny, so the filter takes the measured x in one step only in part.
    EXPECT_NEAR(rig.filtered.pose.pose.position.x, 3.0, 0.2);
    EXPECT_NEAR(rig.filtered.pose.pose.position.z, 0.0, 1e-3);
    const Rpy rpy = rpyOf(rig.filtered.pose.pose.orientation);
    EXPECT_NEAR(rpy.roll, 0.0, 1e-3);
    EXPECT_NEAR(rpy.pitch, 0.0, 1e-3);
    EXPECT_NEAR(rpy.yaw, 0.3, 1e-3);
}

// ---- the configurations that stop the start (the node refuses them with a ConfigError: exit 78)

class RosEkfRefusals : public ::testing::Test
{
  protected:
    /// Builds the node on the test's parameter file plus @p lines: the message of the refusal, or empty.
    static std::string refusalOf(const std::string& lines)
    {
        ParameterFile file(lines);
        hypha::ConfigContext configuration(file.path().c_str());
        EXPECT_TRUE(hypha::enableSimTime(timeAt(kStart)));
        std::string message;
        try {
            RosEkf node;
        } catch (const hypha::ConfigError& error) {
            message = error.what();
        }
        EXPECT_TRUE(hypha::disableSimTime());
        return message;
    }
};

TEST_F(RosEkfRefusals, SmoothLaggedDataTrueIsRefused)
{
    EXPECT_NE(refusalOf("smooth_lagged_data = true\n").find("smooth_lagged_data"), std::string::npos);
}

TEST_F(RosEkfRefusals, EqualFramesAreRefused)
{
    EXPECT_NE(refusalOf("map_frame = \"odom\"\n").find("Invalid frame configuration"), std::string::npos);
}

TEST_F(RosEkfRefusals, ANonPositiveFrequencyIsRefused)
{
    EXPECT_NE(refusalOf("frequency = 0.0\n").find("frequency"), std::string::npos);
}

TEST_F(RosEkfRefusals, AnInputWithoutItsTableIsRefused)
{
    EXPECT_NE(refusalOf("odom_inputs = [\"odom0\", \"odom9\"]\n").find("odom9"), std::string::npos);
}

TEST_F(RosEkfRefusals, AnInputWhoseUpdateVariablesAreAllFalseIsRefused)
{
    const std::string message = refusalOf(
        "[ports.inputs.twist0]\nconfig = [false, false, false, false, false, false, false, false, false, "
        "false, false, false, false, false, false]\n");
    EXPECT_NE(message.find("twist0"), std::string::npos);
    EXPECT_NE(message.find("all its update variables are false"), std::string::npos);
}

TEST_F(RosEkfRefusals, AConfigVectorOfTheWrongLengthIsRefused)
{
    EXPECT_NE(refusalOf("[ports.inputs.twist0]\nconfig = [true, true]\n").find("config"), std::string::npos);
}

TEST_F(RosEkfRefusals, AMatrixOfTheWrongLengthIsRefused)
{
    EXPECT_NE(refusalOf("process_noise_covariance = [1.0, 2.0]\n").find("process_noise_covariance"), std::string::npos);
}

TEST_F(RosEkfRefusals, APerStepAboveTheQueueOfTheTopicIsRefused)
{
    EXPECT_NE(refusalOf("[ports.inputs.twist0]\nper_step = 33\n").find("per_step"), std::string::npos);
}
