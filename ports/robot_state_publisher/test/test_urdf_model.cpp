// The URDF model that replaces urdfdom and kdl_parser: what it accepts, what it refuses, and
// the pose of a joint, which is what KDL::Segment::pose() gave upstream.

#include "robot_state_publisher/urdf_model.h"

#include <gtest/gtest.h>

#include <cmath>
#include <string>

namespace {

using namespace robot_state_publisher;

constexpr double kEps = 1e-12;
constexpr double kPi = 3.14159265358979323846;

std::string robot(const std::string& body)
{
  return "<robot name=\"r\">" + body + "</robot>";
}

const std::string kTwoLinks = "<link name=\"a\"/><link name=\"b\"/>";

std::string joint(const std::string& type, const std::string& inside = "")
{
  return "<joint name=\"j\" type=\"" + type + "\"><parent link=\"a\"/><child link=\"b\"/>" + inside
       + "</joint>";
}

void expectNear(const Vector3& v, double x, double y, double z)
{
  EXPECT_NEAR(v.x, x, kEps);
  EXPECT_NEAR(v.y, y, kEps);
  EXPECT_NEAR(v.z, z, kEps);
}

/// The unit quaternion q and -q are one rotation.
void expectRotation(const Quaternion& q, const Quaternion& expected)
{
  const double same = q.x * expected.x + q.y * expected.y + q.z * expected.z + q.w * expected.w;
  EXPECT_NEAR(std::abs(same), 1.0, kEps);
}

UrdfModel twoLinks(const std::string& type, const std::string& inside = "")
{
  return UrdfModel::parse(robot(kTwoLinks + joint(type, inside)));
}

}  // namespace

TEST(UrdfModel, ReadsTheTreeOfAUrdf)
{
  const UrdfModel model = twoLinks("fixed");
  EXPECT_EQ(model.name, "r");
  EXPECT_EQ(model.root, "a");
  ASSERT_EQ(model.tree.size(), 1U);
  EXPECT_EQ(model.tree.front(), "j");
  EXPECT_EQ(model.joints.at("j").parent_link, "a");
  EXPECT_EQ(model.joints.at("j").child_link, "b");
}

TEST(UrdfModel, ALinkWithNoJointIsATreeOfItsOwn)
{
  const UrdfModel model = UrdfModel::parse(robot("<link name=\"only\"/>"));
  EXPECT_EQ(model.root, "only");
  EXPECT_TRUE(model.tree.empty());
}

TEST(UrdfModel, ParentsComeBeforeChildren)
{
  const UrdfModel model = UrdfModel::parse(robot(
    "<link name=\"a\"/><link name=\"b\"/><link name=\"c\"/>"
    "<joint name=\"z_second\" type=\"fixed\"><parent link=\"b\"/><child link=\"c\"/></joint>"
    "<joint name=\"a_first\" type=\"fixed\"><parent link=\"a\"/><child link=\"b\"/></joint>"));
  ASSERT_EQ(model.tree.size(), 2U);
  EXPECT_EQ(model.tree[0], "a_first");
  EXPECT_EQ(model.tree[1], "z_second");
}

TEST(UrdfModel, ALoopThatTheRootDoesNotReachIsLeftOut)
{
  // kdl_parser walks from the root link: b and c are each other's child and are never reached.
  const UrdfModel model = UrdfModel::parse(robot(
    "<link name=\"a\"/><link name=\"b\"/><link name=\"c\"/>"
    "<joint name=\"bc\" type=\"fixed\"><parent link=\"b\"/><child link=\"c\"/></joint>"
    "<joint name=\"cb\" type=\"fixed\"><parent link=\"c\"/><child link=\"b\"/></joint>"));
  EXPECT_EQ(model.root, "a");
  EXPECT_TRUE(model.tree.empty());
  EXPECT_EQ(model.joints.size(), 2U);
}

TEST(UrdfModel, TheUpstreamUrdfsAreRead)
{
  const std::string dir = RSP_TEST_DIR;
  const UrdfModel   pr2 = UrdfModel::load(dir + "/pr2.urdf");
  EXPECT_EQ(pr2.name, "pr2");
  EXPECT_EQ(pr2.root, "base_footprint");
  EXPECT_EQ(pr2.tree.size(), pr2.joints.size());
  EXPECT_EQ(pr2.joints.at("r_shoulder_pan_joint").type, JointType::Revolute);
  EXPECT_EQ(pr2.joints.at("torso_lift_joint").type, JointType::Prismatic);
  EXPECT_EQ(pr2.joints.at("fl_caster_l_wheel_joint").type, JointType::Continuous);

  EXPECT_EQ(UrdfModel::load(dir + "/one_link.urdf").root, "link1");
  EXPECT_EQ(UrdfModel::load(dir + "/frames_and_slashes.urdf").tree.size(), 12U);
}

TEST(UrdfModel, AMimicJointKeepsItsJointMultiplierAndOffset)
{
  const UrdfModel model = twoLinks(
    "continuous", "<mimic joint=\"other\" multiplier=\"2\" offset=\"0.5\"/>");
  const Joint& j = model.joints.at("j");
  ASSERT_EQ(j.mimic.size(), 1U);
  EXPECT_EQ(j.mimic.front().joint_name, "other");
  EXPECT_DOUBLE_EQ(j.mimic.front().multiplier, 2.0);
  EXPECT_DOUBLE_EQ(j.mimic.front().offset, 0.5);

  // multiplier 1 and offset 0 are the defaults of urdfdom
  const UrdfModel plain = twoLinks("continuous", "<mimic joint=\"other\"/>");
  EXPECT_DOUBLE_EQ(plain.joints.at("j").mimic.front().multiplier, 1.0);
  EXPECT_DOUBLE_EQ(plain.joints.at("j").mimic.front().offset, 0.0);

  EXPECT_TRUE(twoLinks("continuous").joints.at("j").mimic.empty());
}

TEST(UrdfModel, AJointWithoutAnOriginIsAtTheParent)
{
  const Pose pose = twoLinks("fixed").joints.at("j").pose(0.0);
  expectNear(pose.position, 0, 0, 0);
  expectRotation(pose.orientation, {0, 0, 0, 1});
}

TEST(UrdfModel, TheOriginRpyRotatesAboutFixedAxes)
{
  // yaw 90 degrees turns x into y
  const Joint yaw = twoLinks("fixed", "<origin xyz=\"1 2 3\" rpy=\"0 0 1.5707963267948966\"/>")
                      .joints.at("j");
  expectNear(yaw.pose(0).position, 1, 2, 3);
  const Pose turned = compose(yaw.pose(0), {{1, 0, 0}, {}});
  expectNear(turned.position, 1, 3, 3);

  // roll then pitch then yaw about the fixed axes: Rz * Ry * Rx
  const Quaternion rpy = quaternionFromRpy(0.1, 0.2, 0.3);
  const Quaternion expected = compose(
                                compose(
                                  {{}, quaternionFromAxisAngle({0, 0, 1}, 0.3)},
                                  {{}, quaternionFromAxisAngle({0, 1, 0}, 0.2)}),
                                {{}, quaternionFromAxisAngle({1, 0, 0}, 0.1)})
                                .orientation;
  expectRotation(rpy, expected);
  EXPECT_NEAR(std::hypot(std::hypot(rpy.x, rpy.y), std::hypot(rpy.z, rpy.w)), 1.0, kEps);
}

TEST(UrdfModel, ARevolutePositionRotatesAboutTheAxisOfTheJoint)
{
  // the axis defaults to x; the child is not displaced, whatever the angle
  const Joint x = twoLinks("revolute", "<origin xyz=\"5 0 0\"/>").joints.at("j");
  const Pose  pose = x.pose(kPi / 2.0);
  expectNear(pose.position, 5, 0, 0);
  expectRotation(pose.orientation, quaternionFromAxisAngle({1, 0, 0}, kPi / 2.0));

  // the axis is given in the frame of the joint, so the rotation of the origin carries it
  const Joint rotated = twoLinks(
                          "continuous",
                          "<origin xyz=\"1 0 0\" rpy=\"0 0 1.5707963267948966\"/>"
                          "<axis xyz=\"1 0 0\"/>")
                          .joints.at("j");
  const Pose turned = rotated.pose(kPi / 2.0);
  expectNear(turned.position, 1, 0, 0);
  // the joint turns about its own x, which is y in the parent: yaw, then roll
  expectRotation(
    turned.orientation,
    compose({{}, quaternionFromAxisAngle({0, 0, 1}, kPi / 2.0)},
            {{}, quaternionFromAxisAngle({1, 0, 0}, kPi / 2.0)}).orientation);
}

TEST(UrdfModel, TheAxisIsNormalised)
{
  const Joint joint = twoLinks("revolute", "<axis xyz=\"0 0 5\"/>").joints.at("j");
  expectNear(joint.axis, 0, 0, 1);
  expectRotation(joint.pose(0.4).orientation, quaternionFromAxisAngle({0, 0, 1}, 0.4));
}

TEST(UrdfModel, APrismaticPositionSlidesAlongTheAxisOfTheJoint)
{
  const Joint joint = twoLinks(
                        "prismatic",
                        "<origin xyz=\"1 1 0\" rpy=\"0 0 1.5707963267948966\"/><axis xyz=\"1 0 0\"/>")
                        .joints.at("j");
  const Pose pose = joint.pose(2.0);
  // the x of the joint is the y of the parent
  expectNear(pose.position, 1, 3, 0);
  expectRotation(pose.orientation, quaternionFromAxisAngle({0, 0, 1}, kPi / 2.0));
}

TEST(UrdfModel, AFixedPlanarOrFloatingJointDoesNotMove)
{
  for (const char* type : {"fixed", "planar", "floating"}) {
    const Joint joint = twoLinks(type, "<origin xyz=\"1 2 3\"/>").joints.at("j");
    EXPECT_FALSE(joint.moves()) << type;
    expectNear(joint.pose(7.0).position, 1, 2, 3);
  }
  for (const char* type : {"revolute", "continuous", "prismatic"}) {
    EXPECT_TRUE(twoLinks(type).joints.at("j").moves()) << type;
  }
}

TEST(UrdfModel, ElementsOfOtherToolsAreIgnored)
{
  EXPECT_NO_THROW(UrdfModel::parse(robot(
    kTwoLinks
    + "<material name=\"m\"><color rgba=\"1 0 0 1\"/></material>"
      "<joint name=\"j\" type=\"revolute\"><parent link=\"a\"/><child link=\"b\"/>"
      "<limit lower=\"0\" upper=\"1\" effort=\"1\" velocity=\"1\"/>"
      "<dynamics damping=\"0.1\"/></joint>"
      "<transmission name=\"t\"/><gazebo reference=\"a\"/>")));
}

TEST(UrdfModel, ADocumentUrdfdomWouldRefuseIsRefused)
{
  const std::string cases[] = {
    "<robot name=\"r\"",                                                     // not XML
    "<other/>",                                                              // no <robot>
    "<robot><link name=\"a\"/></robot>",                                     // no robot name
    "<robot name=\"r\"/>",                                                   // no link
    robot("<link/>"),                                                        // a link with no name
    robot("<link name=\"a\"/><link name=\"a\"/>"),                           // a link twice
    robot(kTwoLinks + joint("wobbly")),                                      // unknown type
    robot(kTwoLinks + "<joint name=\"j\"><parent link=\"a\"/><child link=\"b\"/></joint>"),  // no type
    robot(kTwoLinks + "<joint name=\"j\" type=\"fixed\"><child link=\"b\"/></joint>"),  // no parent
    robot(kTwoLinks + joint("fixed") + joint("fixed")),                      // a joint twice
    robot("<link name=\"a\"/>" + joint("fixed")),                            // child not found
    robot("<link name=\"b\"/>" + joint("fixed")),                            // parent not found
    robot(kTwoLinks + joint("fixed", "<origin xyz=\"1 2\"/>")),              // two numbers
    robot(kTwoLinks + joint("fixed", "<origin rpy=\"0 0 x\"/>")),            // not a number
    robot(kTwoLinks + joint("fixed", "<origin xyz=\"1 2 nan\"/>")),          // not finite
    robot(kTwoLinks + joint("revolute", "<axis xyz=\"0 0 0\"/>")),           // zero axis
    robot(kTwoLinks + joint("revolute", "<mimic multiplier=\"1\"/>")),       // mimic of nothing
    robot(kTwoLinks + joint("revolute", "<mimic joint=\"x\" offset=\"q\"/>")),  // bad offset
    // two roots
    robot("<link name=\"a\"/><link name=\"b\"/><link name=\"c\"/>"
          "<joint name=\"j\" type=\"fixed\"><parent link=\"a\"/><child link=\"b\"/></joint>"),
    // two parents
    robot("<link name=\"a\"/><link name=\"b\"/><link name=\"c\"/>"
          "<joint name=\"j1\" type=\"fixed\"><parent link=\"a\"/><child link=\"c\"/></joint>"
          "<joint name=\"j2\" type=\"fixed\"><parent link=\"b\"/><child link=\"c\"/></joint>"),
    // no root: every link has a parent
    robot(kTwoLinks
          + "<joint name=\"ab\" type=\"fixed\"><parent link=\"a\"/><child link=\"b\"/></joint>"
            "<joint name=\"ba\" type=\"fixed\"><parent link=\"b\"/><child link=\"a\"/></joint>"),
  };
  for (const std::string& xml : cases) {
    EXPECT_THROW(UrdfModel::parse(xml), UrdfError) << xml;
  }
  EXPECT_THROW(UrdfModel::load(std::string(RSP_TEST_DIR) + "/no_such_file.urdf"), UrdfError);
}
