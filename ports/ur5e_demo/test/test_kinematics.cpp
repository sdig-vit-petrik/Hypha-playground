// The kinematics of the arm over KDL: the forward kinematics against MuJoCo's own (the golden
// file that tools/mjcf_to_urdf.py wrote from the model), and the inverse kinematics against the
// forward ones.

#include "ur5e_demo/kinematics.h"

#include <gtest/gtest.h>

#include <unistd.h>

#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <random>
#include <string>

namespace {

using namespace ur5e_demo;

class Kinematics6 : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        this->configuration = std::make_unique<hypha::ConfigContext>(UR5E_KINEMATICS_CONFIG);
        this->kinematics = std::make_unique<Kinematics>();
    }

    void TearDown() override
    {
        this->kinematics.reset();
        this->configuration.reset();
    }

    std::unique_ptr<hypha::ConfigContext> configuration;
    std::unique_ptr<Kinematics>           kinematics;
};

Joints fromArray(const std::array<double, 6>& values)
{
    return values;
}

double distance(const KDL::Frame& a, const KDL::Frame& b)
{
    const KDL::Twist error = KDL::diff(a, b);
    return std::max(error.vel.Norm(), error.rot.Norm());
}

constexpr Joints kHome{-1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0.0};

}  // namespace

TEST_F(Kinematics6, TheJointsAreTheSixOfTheArmFromTheBase)
{
    const std::vector<std::string> expected{"shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
                                            "wrist_1_joint",      "wrist_2_joint",       "wrist_3_joint"};
    EXPECT_EQ(this->kinematics->jointNames(), expected);
    EXPECT_EQ(this->kinematics->base(), "base_link");
    EXPECT_EQ(this->kinematics->tip(), "tool0");
    EXPECT_DOUBLE_EQ(this->kinematics->upper()[2], 3.1415);   // the elbow
    EXPECT_DOUBLE_EQ(this->kinematics->lower()[2], -3.1415);
    EXPECT_DOUBLE_EQ(this->kinematics->upper()[0], 6.28319);
}

// MuJoCo's attachment_site at six joint positions, from the model that the plant simulates.
TEST_F(Kinematics6, ForwardKinematicsAreMuJoCosOwn)
{
    size_t count = 0;
    for (const hypha::ConfigView pose : hypha::config().list("poses")) {
        const Joints                q = fromArray(pose.required<std::array<double, 6>>("q"));
        const std::array<double, 3> position = pose.required<std::array<double, 3>>("position");
        const std::array<double, 9> rotation = pose.required<std::array<double, 9>>("rotation");
        const KDL::Frame            frame = this->kinematics->forward(q);
        for (size_t i = 0; i < 3; ++i) {
            EXPECT_NEAR(frame.p(static_cast<int>(i)), position[i], 1e-8) << "pose " << count << " axis " << i;
        }
        for (int row = 0; row < 3; ++row) {
            for (int column = 0; column < 3; ++column) {
                EXPECT_NEAR(frame.M(row, column), rotation[static_cast<size_t>(row * 3 + column)], 1e-8)
                    << "pose " << count << " (" << row << ", " << column << ")";
            }
        }
        ++count;
    }
    EXPECT_EQ(count, 6U);
}

TEST_F(Kinematics6, TheHomePoseIsTheToolPointingDown)
{
    const KDL::Frame home = this->kinematics->forward(kHome);
    EXPECT_NEAR(home.p.x(), -0.134, 1e-3);
    EXPECT_NEAR(home.p.y(), 0.492, 1e-3);
    EXPECT_NEAR(home.p.z(), 0.488, 1e-3);
    EXPECT_NEAR(home.M.UnitZ().z(), -1.0, 1e-4);  // the z of the tool is down
    const Pose pose = toPose(home);
    EXPECT_NEAR(std::abs(pose.rpy[0]), 3.14159265, 1e-4);
}

TEST_F(Kinematics6, InverseKinematicsPutTheToolWhereTheForwardOnesSay)
{
    std::mt19937                           random(11);
    std::uniform_real_distribution<double> perturb(-0.4, 0.4);
    for (int trial = 0; trial < 50; ++trial) {
        Joints q = kHome;
        for (double& value : q) {
            value += perturb(random);
        }
        const KDL::Frame target = this->kinematics->forward(q);
        // from a seed 0.1 rad off, the nearest solution is the one that made the target
        Joints seed = q;
        for (double& value : seed) {
            value += 0.1 * perturb(random) / 0.4;
        }
        const std::optional<Joints> solved = this->kinematics->inverse(target, seed);
        ASSERT_TRUE(solved.has_value()) << "trial " << trial;
        EXPECT_LT(distance(this->kinematics->forward(*solved), target), 1e-6) << "trial " << trial;
        for (size_t i = 0; i < kJoints; ++i) {
            EXPECT_NEAR((*solved)[i], q[i], 1e-3) << "trial " << trial << " joint " << i;
            EXPECT_GE((*solved)[i], this->kinematics->lower()[i]);
            EXPECT_LE((*solved)[i], this->kinematics->upper()[i]);
        }
    }
}

TEST_F(Kinematics6, ATargetOutOfReachHasNoSolution)
{
    // the arm reaches 0.85 m
    const KDL::Frame far(KDL::Rotation::RPY(3.14159265, 0.0, 0.0), KDL::Vector(2.0, 0.0, 0.5));
    EXPECT_FALSE(this->kinematics->inverse(far, kHome).has_value());
    // and one inside the base
    const KDL::Frame inside(KDL::Rotation::RPY(3.14159265, 0.0, 0.0), KDL::Vector(0.0, 0.0, 0.0));
    EXPECT_FALSE(this->kinematics->inverse(inside, kHome).has_value());
}

TEST_F(Kinematics6, APoseSurvivesTheFixedAxisRollPitchYawRoundTrip)
{
    const Pose pose{{0.1, -0.2, 0.3}, {0.3, -0.4, 2.0}};
    const Pose again = toPose(toFrame(pose));
    for (size_t i = 0; i < 3; ++i) {
        EXPECT_NEAR(again.position[i], pose.position[i], 1e-12);
        EXPECT_NEAR(again.rpy[i], pose.rpy[i], 1e-9);
    }
}

namespace {

/// A parameter file with the chain @p chain, written to a file of its own.
class ChainFile
{
  public:
    explicit ChainFile(const std::string& chain)
    {
        static int counter = 0;
        this->path_ = (std::filesystem::temp_directory_path()
                       / ("ur5e_chain_" + std::to_string(::getpid()) + "_" + std::to_string(counter++) + ".toml"))
                          .string();
        std::ofstream(this->path_) << chain;
    }
    ~ChainFile()
    {
        std::error_code ignored;
        std::filesystem::remove(this->path_, ignored);
    }
    const std::string& path() const
    {
        return this->path_;
    }

  private:
    std::string path_;
};

std::string revolute(const std::string& name, const std::string& axis = "[0, 0, 1]", const std::string& range = "lower = -3.0\nupper = 3.0")
{
    return "[[chain.joints]]\nname = \"" + name + "\"\ntype = \"revolute\"\nxyz = [0, 0, 0.1]\nrpy = [0, 0, 0]\naxis = " + axis + "\n" + range + "\n\n";
}

void expectRefused(const std::string& chain)
{
    const ChainFile                 file(chain);
    const hypha::ConfigContext      configuration(file.path());
    EXPECT_THROW(Kinematics{}, hypha::ConfigError) << chain;
}

}  // namespace

TEST(KinematicsConfig, AChainThatIsNoArmOfSixJointsIsRefused)
{
    std::string five = "[chain]\nbase = \"b\"\ntip = \"t\"\n";
    for (int i = 0; i < 5; ++i) {
        five += revolute("j" + std::to_string(i));
    }
    expectRefused(five);
    expectRefused(five + revolute("j5") + revolute("j6"));  // seven
    expectRefused("[chain]\nbase = \"b\"\ntip = \"t\"\n");                              // none
}

TEST(KinematicsConfig, AJointThatCannotTurnIsRefused)
{
    std::string head = "[chain]\nbase = \"b\"\ntip = \"t\"\n";
    for (int i = 0; i < 5; ++i) {
        head += revolute("j" + std::to_string(i));
    }
    expectRefused(head + revolute("j5", "[0, 0, 0]"));                                  // an axis of no length
    expectRefused(head + revolute("j5", "[0, 0, 1]", "lower = 1.0\nupper = 1.0"));       // an empty range
    expectRefused(head + "[[chain.joints]]\nname = \"p\"\ntype = \"prismatic\"\nxyz = [0, 0, 0]\nrpy = [0, 0, 0]\n\n");
}
