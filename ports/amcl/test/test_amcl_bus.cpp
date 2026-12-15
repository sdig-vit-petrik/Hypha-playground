// amcl on the bus: what upstream's rostests did with Stage and a bag, with a world of this test's own.
// The node runs in this process on host time, with the parameter file of test/amcl_test.toml. The
// test is the rest of the system: it serves static_map, publishes the scans, the odometry on /tf and
// the laser's place on /tf_static, and reads /tf, /amcl_pose and /particlecloud; and it calls
// global_localization, request_nomotion_update and set_map over the bus. The services are request and
// reply topics (ports/request_reply).

#include <hypha/hypha.h>
#include <hypha/testing/bus.h>
#include <hypha/tf/broadcaster.h>
#include <hypha/tf/transform_buffer.h>

#include "amcl/amcl_node.h"
#include "request_reply/request_reply.h"
#include "world.h"

#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <vector>

namespace {

using namespace hypha::literals;
using amcl::AmclNode;
using amcl::Transform;
using amcl_test::Pose;

constexpr Pose kOdomInMap{1.5, -0.7, 0.3};
constexpr Pose kMount{0.1, 0.0, 0.0};

template <typename M>
struct Collect
{
    std::vector<M>* received;

    void operator()(const typename hypha::testing::Subscriber<M>::ConstPtr& message) const
    {
        this->received->push_back(*message);
    }
};

using GetMapCall = request_reply::Call<map_server_msgs::GetMap>;
using GetMapReply = request_reply::Reply<map_server_msgs::GetMap>;

/// The server of static_map: each call is answered with the map.
struct MapServer
{
    hypha::testing::Publisher<GetMapReply>* replies;
    const nav_msgs::OccupancyGrid* map;
    int*                           calls;

    void operator()(const hypha::testing::Subscriber<GetMapCall>::ConstPtr& call) const
    {
        GetMapReply reply;
        reply.id = call->id;
        reply.response.map = *this->map;
        ++*this->calls;
        static_cast<void>(this->replies->publish(reply));
    }
};

class AmclBus : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        this->map = amcl_test::hall();
        this->route = amcl_test::route();
        this->node.emplace("amcl_bus", AMCL_TEST_CONFIG);
        // the map: the service of map_server, which the filter asks for at its start
        this->mapReplies.emplace(this->node->advertise<GetMapReply>(hypha::Topic{"/static_map/reply"}));
        this->mapCalls.emplace(this->node->subscribe<GetMapCall>(
            hypha::Topic{"/static_map/request"}, MapServer{&*this->mapReplies, &this->map, &this->mapRequests}));
        this->tfPublisher.emplace(*this->node);
        this->staticPublisher.emplace(*this->node);
        this->scanPublisher.emplace(this->node->advertise<sensor_msgs::LaserScan>(hypha::Topic{"/scan"}));
        this->tfSubscriber.emplace(this->node->subscribe<tf2_msgs::TFMessage>(hypha::Topic{"/tf"}, Collect<tf2_msgs::TFMessage>{&this->tfMessages}));
        this->poseSubscriber.emplace(this->node->subscribe<geometry_msgs::PoseWithCovarianceStamped>(
            hypha::Topic{"/amcl_pose"}, Collect<geometry_msgs::PoseWithCovarianceStamped>{&this->poses}));

        // the laser is on the base, once and for all
        geometry_msgs::TransformStamped laser = amcl_test::stamped(
            Transform::fromPlanar(kMount.x, kMount.y, kMount.yaw), "base_link", "laser", hypha::toRosTime(hypha::now()));
        ASSERT_TRUE(this->staticPublisher->send(laser));

        this->amcl = std::make_unique<AmclNode>();
        const auto started = this->amcl->start();
        ASSERT_TRUE(started.has_value()) << started.error();
    }

    void TearDown() override
    {
        this->poseSubscriber.reset();
        this->tfSubscriber.reset();
        this->scanPublisher.reset();
        this->staticPublisher.reset();
        this->tfPublisher.reset();
        this->amcl.reset();
        this->mapCalls.reset();
        this->mapReplies.reset();
        this->node.reset();
    }

    /// The robot at pose @p k of the route: its odometry on /tf and its scan on /scan, stamped now.
    void publish(size_t k)
    {
        const Pose&               base = this->route.at(k);
        const hypha_msgs::RosTime stamp = hypha::toRosTime(hypha::now());
        ASSERT_TRUE(this->tfPublisher->send(
            amcl_test::stamped(amcl_test::odomToBase(base, kOdomInMap), "odom", "base_link", stamp)));
        ASSERT_TRUE(this->scanPublisher->publish(amcl_test::scanFrom(this->map, base, kMount, stamp)));
    }

    void run(std::chrono::milliseconds span)
    {
        const auto end = std::chrono::steady_clock::now() + span;
        while (std::chrono::steady_clock::now() < end) {
            ASSERT_TRUE(this->node->runFor(1_ms).ok());
        }
    }

    /// Drives the route from @p from to @p to at 20 scans a second.
    void driveRoute(size_t from, size_t to)
    {
        for (size_t k = from; k < to && !this->HasFatalFailure(); ++k) {
            this->publish(k);
            this->run(std::chrono::milliseconds(50));
        }
    }

    /// The pose of the odom frame in the map frame, from the newest map to odom transform on /tf.
    std::optional<Pose> publishedOdomInMap() const
    {
        for (auto message = this->tfMessages.rbegin(); message != this->tfMessages.rend(); ++message) {
            for (const auto& transform : message->transforms) {
                if (transform.header.frame_id == "map" && transform.child_frame_id == "odom") {
                    const Transform t = Transform::fromMsg(transform.transform);
                    return Pose{t.origin().x, t.origin().y, t.yaw()};
                }
            }
        }
        return std::nullopt;
    }

    nav_msgs::OccupancyGrid                          map;
    std::vector<Pose>                                route;
    std::optional<hypha::testing::Bus>                       node;
    std::optional<hypha::testing::Publisher<GetMapReply>>     mapReplies;
    std::optional<hypha::testing::Subscriber<GetMapCall>>     mapCalls;
    std::unique_ptr<AmclNode>                        amcl;
    std::optional<hypha::TransformBroadcaster>       tfPublisher;
    std::optional<hypha::StaticTransformBroadcaster> staticPublisher;
    std::optional<hypha::testing::Publisher<sensor_msgs::LaserScan>> scanPublisher;
    std::optional<hypha::testing::Subscriber<tf2_msgs::TFMessage>> tfSubscriber;
    std::optional<hypha::testing::Subscriber<geometry_msgs::PoseWithCovarianceStamped>> poseSubscriber;
    std::vector<tf2_msgs::TFMessage>                 tfMessages;
    std::vector<geometry_msgs::PoseWithCovarianceStamped> poses;
    int                                              mapRequests{0};
};

}  // namespace

// The map comes from the service, the scans and the odometry from the bus, and the transform of map to
// odom is on /tf: basic_localization of upstream's rostests.
TEST_F(AmclBus, ItGetsTheMapFromTheServiceAndLocalizesTheRobot)
{
    this->run(std::chrono::milliseconds(300));   // the first step asks for the map, the server answers
    this->driveRoute(0, this->route.size());
    this->run(std::chrono::milliseconds(200));

    EXPECT_GE(this->mapRequests, 1);
    EXPECT_TRUE(this->amcl->hasMap());
    const std::optional<Pose> odom = this->publishedOdomInMap();
    ASSERT_TRUE(odom.has_value()) << "no transform of map to odom on /tf";
    EXPECT_NEAR(odom->x, kOdomInMap.x, 0.15);
    EXPECT_NEAR(odom->y, kOdomInMap.y, 0.15);
    EXPECT_NEAR(std::atan2(std::sin(odom->yaw - kOdomInMap.yaw), std::cos(odom->yaw - kOdomInMap.yaw)), 0.0, 0.06);

    ASSERT_FALSE(this->poses.empty());
    EXPECT_NEAR(this->poses.back().pose.pose.position.x, this->route.back().x, 0.15);
    EXPECT_NEAR(this->poses.back().pose.pose.position.y, this->route.back().y, 0.15);
}

// The transform of map to odom is what a listener needs to put the robot in the map: a transform
// buffer on the bus finds the base in the map, where the robot is.
TEST_F(AmclBus, ATransformBufferOnTheBusFindsTheRobotInTheMap)
{
    hypha::TransformBuffer buffer{*this->node};
    this->run(std::chrono::milliseconds(300));
    this->driveRoute(0, 60);
    this->run(std::chrono::milliseconds(100));
    const auto found = buffer.lookupLatest("map", "base_link");
    ASSERT_TRUE(found.has_value()) << std::string(hypha::name(found.error()));
    EXPECT_NEAR(found->transform.translation.x, this->route.at(59).x, 0.25);
    EXPECT_NEAR(found->transform.translation.y, this->route.at(59).y, 0.25);
}

// The two services over the bus: a client that is not the node calls them on their request topics and reads the
// replies of its ids.
TEST_F(AmclBus, ItServesGlobalLocalizationAndNoMotionUpdateOverTheBus)
{
    using EmptyCall = request_reply::Call<std_srvs::Empty>;
    using EmptyReply = request_reply::Reply<std_srvs::Empty>;
    auto                    global = this->node->advertise<EmptyCall>(hypha::Topic{"/global_localization/request"});
    auto                    nomotion = this->node->advertise<EmptyCall>(hypha::Topic{"/request_nomotion_update/request"});
    std::vector<EmptyReply> replies;
    auto globalReplies = this->node->subscribe<EmptyReply>(hypha::Topic{"/global_localization/reply"}, Collect<EmptyReply>{&replies});
    auto nomotionReplies = this->node->subscribe<EmptyReply>(hypha::Topic{"/request_nomotion_update/reply"}, Collect<EmptyReply>{&replies});
    this->run(std::chrono::milliseconds(300));
    this->driveRoute(0, 10);

    EmptyCall call;
    call.id = 21;
    ASSERT_TRUE(global.publish(call));
    call.id = 22;
    ASSERT_TRUE(nomotion.publish(call));
    // the requests are read by a step of the node: a scan, or the fallback step
    for (int i = 0; i < 40 && replies.size() < 2; ++i) {
        this->publish(10);
        this->run(std::chrono::milliseconds(50));
    }
    ASSERT_EQ(replies.size(), 2U);
    EXPECT_TRUE(replies[0].ok());
    EXPECT_TRUE(replies[1].ok());
    EXPECT_EQ(replies[0].id + replies[1].id, 43U);
}

TEST_F(AmclBus, ItAnswersACallOfSetMapThatCarriesAMap)
{
    using SetMapCall = request_reply::Call<nav_msgs::SetMap>;
    using SetMapReply = request_reply::Reply<nav_msgs::SetMap>;
    auto                     client = this->node->advertise<SetMapCall>(hypha::Topic{"/set_map/request"});
    std::vector<SetMapReply> replies;
    auto subscription = this->node->subscribe<SetMapReply>(hypha::Topic{"/set_map/reply"}, Collect<SetMapReply>{&replies});
    this->run(std::chrono::milliseconds(300));
    SetMapCall call;
    call.id = 31;
    call.request.map = this->map;
    call.request.initial_pose.header.frame_id = "map";
    call.request.initial_pose.pose.pose.position.x = this->route.at(0).x;
    call.request.initial_pose.pose.pose.position.y = this->route.at(0).y;
    call.request.initial_pose.pose.pose.orientation.z = std::sin(this->route.at(0).yaw / 2.0);
    call.request.initial_pose.pose.pose.orientation.w = std::cos(this->route.at(0).yaw / 2.0);
    ASSERT_TRUE(client.publish(call));   // a 43 kB map: the topic grows to it
    for (int i = 0; i < 40 && replies.empty(); ++i) {
        this->publish(0);
        this->run(std::chrono::milliseconds(50));
    }
    ASSERT_EQ(replies.size(), 1U);
    EXPECT_EQ(replies.front().id, 31U);
    EXPECT_TRUE(replies.front().ok());
    EXPECT_TRUE(replies.front().response.success);
}
