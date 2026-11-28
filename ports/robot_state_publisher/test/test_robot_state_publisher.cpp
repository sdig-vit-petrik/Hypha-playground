// The transforms of RobotStatePublisher, the upstream tests that read them from the tf of a
// running node: test_one_link, test_two_links_fixed_joint, test_two_links_moving_joint and
// test_frames_and_slashes. No node and no bus: the class computes, it sends nothing.

#include "robot_state_publisher/robot_state_publisher.h"

#include <gtest/gtest.h>

#include <cmath>
#include <string>
#include <vector>

namespace {

using namespace robot_state_publisher;
using geometry_msgs::TransformStamped;

constexpr double kEps = 0.01;  // EPS of upstream's tests

hypha_msgs::RosTime stamp(uint32_t secs, uint32_t nsecs = 0)
{
  hypha_msgs::RosTime time{};
  time.secs = secs;
  time.nsecs = nsecs;
  return time;
}

RobotStatePublisher publisherOf(const std::string& urdf)
{
  return RobotStatePublisher(UrdfModel::load(std::string(RSP_TEST_DIR) + "/" + urdf));
}

}  // namespace

// test_one_link: a robot of one link has no transform to publish.
TEST(RobotStatePublisher, ARobotOfOneLinkHasNoTransform)
{
  const RobotStatePublisher publisher = publisherOf("one_link.urdf");
  EXPECT_TRUE(publisher.movingSegments().empty());
  EXPECT_TRUE(publisher.fixedSegments().empty());
  EXPECT_TRUE(publisher.fixedTransforms(stamp(1), "").empty());
  EXPECT_TRUE(publisher.transforms({{"joint1", 1.0}}, stamp(1), "").empty());
}

// test_two_links_fixed_joint: link1 to link2 is published without a joint state.
TEST(RobotStatePublisher, AFixedJointIsPublishedAsItIs)
{
  const RobotStatePublisher publisher = publisherOf("two_links_fixed_joint.urdf");
  EXPECT_TRUE(publisher.movingSegments().empty());
  ASSERT_EQ(publisher.fixedSegments().size(), 1U);

  const std::vector<TransformStamped> fixed = publisher.fixedTransforms(stamp(12, 34), "");
  ASSERT_EQ(fixed.size(), 1U);
  EXPECT_EQ(fixed[0].header.frame_id, "link1");
  EXPECT_EQ(fixed[0].child_frame_id, "link2");
  EXPECT_EQ(fixed[0].header.stamp.secs, 12U);
  EXPECT_EQ(fixed[0].header.stamp.nsecs, 34U);
  EXPECT_NEAR(fixed[0].transform.translation.x, 5.0, kEps);
  EXPECT_NEAR(fixed[0].transform.translation.y, 0.0, kEps);
  EXPECT_NEAR(fixed[0].transform.translation.z, 0.0, kEps);
  // rpy = (0, 0, 1.57)
  EXPECT_NEAR(fixed[0].transform.rotation.z, std::sin(1.57 / 2.0), 1e-9);
  EXPECT_NEAR(fixed[0].transform.rotation.w, std::cos(1.57 / 2.0), 1e-9);

  // a joint state does not move a fixed joint, and it is not a joint of the URDF: no transform
  EXPECT_TRUE(publisher.transforms({{"joint1", 2.0}}, stamp(1), "").empty());
}

// test_two_links_moving_joint: link1 to link2 follows the position of joint1 (pi about x,
// from an origin at (5, 0, 0), so the child stays at (5, 0, 0)).
TEST(RobotStatePublisher, AMovingJointIsPublishedAtItsPosition)
{
  const RobotStatePublisher publisher = publisherOf("two_links_moving_joint.urdf");
  EXPECT_TRUE(publisher.fixedSegments().empty());
  ASSERT_EQ(publisher.movingSegments().size(), 1U);
  EXPECT_TRUE(publisher.fixedTransforms(stamp(1), "").empty());

  const std::vector<TransformStamped> moving =
    publisher.transforms({{"joint1", M_PI}}, stamp(7, 8), "");
  ASSERT_EQ(moving.size(), 1U);
  EXPECT_EQ(moving[0].header.frame_id, "link1");
  EXPECT_EQ(moving[0].child_frame_id, "link2");
  EXPECT_EQ(moving[0].header.stamp.secs, 7U);
  EXPECT_EQ(moving[0].header.stamp.nsecs, 8U);
  EXPECT_NEAR(moving[0].transform.translation.x, 5.0, kEps);
  EXPECT_NEAR(moving[0].transform.translation.y, 0.0, kEps);
  EXPECT_NEAR(moving[0].transform.translation.z, 0.0, kEps);

  // the rotation follows the position: 0 gives the origin's own, pi turns it about x
  const auto at = [&publisher](double position) {
    return publisher.transforms({{"joint1", position}}, stamp(1), "").at(0).transform.rotation;
  };
  EXPECT_NEAR(at(0.0).x, 0.0, 1e-9);
  EXPECT_NEAR(std::abs(at(M_PI).x), std::cos(1.57 / 2.0), 1e-9);  // about x, then the yaw
}

TEST(RobotStatePublisher, AJointStateOfAnUnknownJointIsLeftOut)
{
  const RobotStatePublisher publisher = publisherOf("two_links_moving_joint.urdf");
  const std::vector<TransformStamped> moving =
    publisher.transforms({{"joint1", 1.0}, {"no_such_joint", 2.0}}, stamp(1), "");
  EXPECT_EQ(moving.size(), 1U);
}

// The kinematic chain: a joint's transform is in its parent link, not in the root.
TEST(RobotStatePublisher, EachTransformIsRelativeToItsParentLink)
{
  const RobotStatePublisher publisher = RobotStatePublisher(UrdfModel::parse(R"(
    <robot name="arm">
      <link name="base"/><link name="upper"/><link name="fore"/><link name="hand"/>
      <joint name="shoulder" type="revolute"><parent link="base"/><child link="upper"/>
        <origin xyz="0 0 1"/><axis xyz="0 1 0"/></joint>
      <joint name="elbow" type="prismatic"><parent link="upper"/><child link="fore"/>
        <origin xyz="1 0 0"/><axis xyz="1 0 0"/></joint>
      <joint name="wrist" type="fixed"><parent link="fore"/><child link="hand"/>
        <origin xyz="0 0 0.5"/></joint>
    </robot>)"));
  const std::vector<TransformStamped> moving =
    publisher.transforms({{"elbow", 0.25}, {"shoulder", 1.0}}, stamp(1), "");
  ASSERT_EQ(moving.size(), 2U);
  // in the order of the joint positions' map, by joint name
  EXPECT_EQ(moving[0].child_frame_id, "fore");
  EXPECT_EQ(moving[0].header.frame_id, "upper");
  EXPECT_NEAR(moving[0].transform.translation.x, 1.25, 1e-12);
  EXPECT_EQ(moving[1].child_frame_id, "upper");
  EXPECT_EQ(moving[1].header.frame_id, "base");
  EXPECT_NEAR(moving[1].transform.translation.z, 1.0, 1e-12);
  EXPECT_NEAR(moving[1].transform.rotation.y, std::sin(0.5), 1e-12);
  EXPECT_NEAR(moving[1].transform.rotation.w, std::cos(0.5), 1e-12);

  const std::vector<TransformStamped> fixed = publisher.fixedTransforms(stamp(1), "");
  ASSERT_EQ(fixed.size(), 1U);
  EXPECT_EQ(fixed[0].header.frame_id, "fore");
  EXPECT_EQ(fixed[0].child_frame_id, "hand");
}

TEST(RobotStatePublisher, AFloatingJointIsNotPublishedAndAPlanarOneIsFixed)
{
  const RobotStatePublisher publisher = RobotStatePublisher(UrdfModel::parse(R"(
    <robot name="drifter">
      <link name="world"/><link name="body"/><link name="tool"/>
      <joint name="drift" type="floating"><parent link="world"/><child link="body"/></joint>
      <joint name="slide" type="planar"><parent link="body"/><child link="tool"/>
        <origin xyz="1 0 0"/></joint>
    </robot>)"));
  EXPECT_TRUE(publisher.movingSegments().empty());
  ASSERT_EQ(publisher.fixedSegments().size(), 1U);   // slide: KDL has no planar joint
  EXPECT_EQ(publisher.fixedSegments().begin()->first, "slide");
  // the subtree of the floating joint is still published
  EXPECT_EQ(publisher.fixedTransforms(stamp(1), "").at(0).child_frame_id, "tool");
}

TEST(RobotStatePublisher, ThePrefixReplicatesTf1)
{
  EXPECT_EQ(prefix_frame("", "link"), "link");
  EXPECT_EQ(prefix_frame("foo", "link"), "foo/link");
  EXPECT_EQ(prefix_frame("/foo", "link"), "foo/link");        // the prefix loses its slash
  EXPECT_EQ(prefix_frame("foo/", "link"), "foo//link");
  EXPECT_EQ(prefix_frame("foo", "/link"), "link");            // a rooted frame is not prefixed
  EXPECT_EQ(prefix_frame("", "/link"), "link");
  EXPECT_EQ(prefix_frame("", "//link"), "/link");             // and loses one slash only
  EXPECT_EQ(prefix_frame("/", "link"), "/link");
}

// test_frames_and_slashes: eight prefixes of upstream's launch file, each with the names of
// the 13 links that test_frames_and_slashes expects on /tf_static. link1 is the root; link n
// is n + 1 away on x.
TEST(RobotStatePublisher, TheFrameNamesOfUpstreamsSlashAndPrefixCases)
{
  struct Case
  {
    std::string              prefix;
    std::vector<std::string> expected;
  };
  const std::vector<Case> cases{
    {"", {"link1", "link2", "/link3", "link4/", "link5//", "link6/", "/link7/", "link8//",
          "/link9//", "/li/nk10//", "/li//nk11//", "li/nk12", "li//nk13"}},
    {"foo", {"foo/link1", "link2", "/link3", "foo/link4/", "foo/link5//", "link6/", "/link7/",
             "link8//", "/link9//", "/li/nk10//", "/li//nk11//", "foo/li/nk12", "foo/li//nk13"}},
    {"foo/", {"foo//link1", "link2", "/link3", "foo//link4/", "foo//link5//", "link6/", "/link7/",
              "link8//", "/link9//", "/li/nk10//", "/li//nk11//", "foo//li/nk12", "foo//li//nk13"}},
    {"/foo", {"foo/link1", "link2", "/link3", "foo/link4/", "foo/link5//", "link6/", "/link7/",
              "link8//", "/link9//", "/li/nk10//", "/li//nk11//", "foo/li/nk12", "foo/li//nk13"}},
    {"//foo", {"/foo/link1", "link2", "/link3", "/foo/link4/", "/foo/link5//", "link6/", "/link7/",
               "link8//", "/link9//", "/li/nk10//", "/li//nk11//", "/foo/li/nk12",
               "/foo/li//nk13"}},
    {"foo//", {"foo///link1", "link2", "/link3", "foo///link4/", "foo///link5//", "link6/",
               "/link7/", "link8//", "/link9//", "/li/nk10//", "/li//nk11//", "foo///li/nk12",
               "foo///li//nk13"}},
    {"fo/o", {"fo/o/link1", "link2", "/link3", "fo/o/link4/", "fo/o/link5//", "link6/", "/link7/",
              "link8//", "/link9//", "/li/nk10//", "/li//nk11//", "fo/o/li/nk12",
              "fo/o/li//nk13"}},
    {"/", {"/link1", "link2", "/link3", "/link4/", "/link5//", "link6/", "/link7/", "link8//",
           "/link9//", "/li/nk10//", "/li//nk11//", "/li/nk12", "/li//nk13"}},
  };

  const RobotStatePublisher publisher = publisherOf("frames_and_slashes.urdf");
  for (const Case& c : cases) {
    SCOPED_TRACE("tf_prefix '" + c.prefix + "'");
    const std::vector<TransformStamped> fixed = publisher.fixedTransforms(stamp(1), c.prefix);
    ASSERT_EQ(fixed.size(), 12U);
    for (size_t n = 1; n < c.expected.size(); ++n) {
      bool found = false;
      for (const TransformStamped& transform : fixed) {
        if (transform.header.frame_id == c.expected[0] && transform.child_frame_id == c.expected[n]) {
          found = true;
          EXPECT_NEAR(transform.transform.translation.x, static_cast<double>(n + 1), kEps)
            << "frames " << c.expected[0] << " and " << c.expected[n];
        }
      }
      EXPECT_TRUE(found) << "expected " << c.expected[0] << " and " << c.expected[n];
    }
  }
}
