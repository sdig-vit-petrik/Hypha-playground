/// The probe on the bus, with publishers of the test in the place of the stack: what its line says, and that a file it refuses is refused.

#include "soak_probe/soak_probe_node.h"

#include <gtest/gtest.h>

#include <hypha/backend/raw_publisher.h>
#include <nav_msgs/OccupancyGrid.h>

#include <unistd.h>

#include <algorithm>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

namespace {

namespace fs = std::filesystem;

class Probe : public ::testing::Test
{
  protected:
    void SetUp() override
    {
        dir_ = fs::temp_directory_path() / ("soak_probe_" + std::to_string(::getpid()));
        fs::remove_all(dir_);
        fs::create_directories(dir_);
        ::setenv("SOAK_OUT", dir_.c_str(), 1);
        ::setenv("SOAK_NODES", "crop_box_filter,ekf_localizer", 1);
        ::setenv("SOAK_PERIOD_S", "60", 1);
    }
    void TearDown() override { fs::remove_all(dir_); }

    std::string written() const
    {
        std::ifstream     file(dir_ / "probe.jsonl");
        std::stringstream text;
        text << file.rdbuf();
        return text.str();
    }

    fs::path dir_;
};

/// Counts what came, so that the test waits for the bus and not for a time
struct Counter
{
    size_t count{0};
    template <typename M>
    void on(const M&)
    {
        ++count;
    }
};

hypha_msgs::NodeState stateOf(const std::string& node, uint8_t state)
{
    hypha_msgs::NodeState message;
    message.node = node;
    message.state = state;
    message.log_lines_dropped = 0;
    message.log_write_failures = 0;
    return message;
}

TEST_F(Probe, TheLineSaysWhatWasOnTheBus)
{
    hypha::Node node("soak_probe", SOAK_PROBE_CONFIG);
    Counter     seen;
    size_t      sent = 0;
    {
        soak_probe::SoakProbe probe;
        probe.setup(node);
        auto pose = node.advertise<nav_msgs::Odometry>(hypha::Topic{"/localization/kinematic_state"});
        auto truth = node.advertise<nav_msgs::Odometry>(hypha::Topic{"/soak/truth/odometry"});
        auto tracks = node.advertise<autoware_perception_msgs::TrackedObjects>(hypha::Topic{"/perception/object_recognition/tracking/objects"});
        auto objects = node.advertise<autoware_perception_msgs::TrackedObjects>(hypha::Topic{"/soak/truth/objects"});
        auto crop = node.advertise<hypha_msgs::NodeState>(hypha::Topic{"/crop_box_filter/state"});
        auto ekf = node.advertise<hypha_msgs::NodeState>(hypha::Topic{"/ekf_localizer/state"});
        // the subscribers of the test, on the same topics: what they have, the probe has after one more turn
        std::vector<hypha::Subscriber<nav_msgs::Odometry>>                       odometries;
        std::vector<hypha::Subscriber<autoware_perception_msgs::TrackedObjects>> sets;
        std::vector<hypha::Subscriber<hypha_msgs::NodeState>>                    states;
        for (const char* topic : {"/localization/kinematic_state", "/soak/truth/odometry"}) {
            odometries.push_back(node.subscribe<nav_msgs::Odometry>(hypha::Topic{topic}, [&](const auto& m) { seen.on(m); }));
        }
        for (const char* topic : {"/perception/object_recognition/tracking/objects", "/soak/truth/objects"}) {
            sets.push_back(node.subscribe<autoware_perception_msgs::TrackedObjects>(hypha::Topic{topic}, [&](const auto& m) { seen.on(m); }));
        }
        for (const char* topic : {"/crop_box_filter/state", "/ekf_localizer/state"}) {
            states.push_back(node.subscribe<hypha_msgs::NodeState>(hypha::Topic{topic}, [&](const auto& m) { seen.on(m); }));
        }
        ASSERT_TRUE(node.runFor(hypha::Duration::fromMillis(20)).ok());  // the publishers admit the subscribers

        const hypha::Time start = hypha::now();
        for (int i = 0; i < 3; ++i) {
            nav_msgs::Odometry message;
            message.header.stamp = hypha::toRosTime(start + hypha::Duration::fromMillis(10) * i);
            message.header.frame_id = "map";
            message.pose.pose.position.x = 1.0;
            message.pose.pose.orientation.w = 1.0;
            ASSERT_TRUE(truth.publish(message));
            message.pose.pose.position.x = 1.25;
            ASSERT_TRUE(pose.publish(message));
            sent += 2;
        }
        autoware_perception_msgs::TrackedObjects set;
        set.header.stamp = hypha::toRosTime(start);
        set.header.frame_id = "map";
        ASSERT_TRUE(tracks.publish(set));
        set.objects.resize(1);
        set.objects[0].classification.resize(1);
        set.objects[0].classification[0].label = autoware_perception_msgs::ObjectClassification::CAR;
        ASSERT_TRUE(objects.publish(set));
        ASSERT_TRUE(crop.publish(stateOf("crop_box_filter", hypha_msgs::NodeState::INPUTS_USABLE)));
        hypha_msgs::NodeState bad = stateOf("ekf_localizer", hypha_msgs::NodeState::DEGRADED);
        bad.inputs.resize(1);
        bad.inputs[0].topic = "/sensing/gnss/pose\"\n";  // a text that would break the line
        bad.inputs[0].verdict = hypha_msgs::RequiredInput::STALE;
        bad.inputs[0].dropped = 7;
        ASSERT_TRUE(ekf.publish(bad));
        sent += 4;
        while (seen.count < sent) {
            ASSERT_TRUE(node.runFor(hypha::Duration::fromMillis(10)).ok());
        }
        ASSERT_TRUE(node.runFor(hypha::Duration::fromMillis(10)).ok());
        EXPECT_EQ(this->written(), "");  // the minute is not over
    }  // the probe writes the rest of its window when it ends
    const std::string text = this->written();
    EXPECT_EQ(std::ranges::count(text, '\n'), 1) << text;
    for (const char* expected : {R"("/localization/kinematic_state":[3,)", R"("/perception/object_recognition/tracking/objects":[1,)",
                                 R"("/perception/obstacle_segmentation/pointcloud":[0,)", R"("crop_box_filter":[1,0,0,0,0,0,0,0])", R"("ekf_localizer":[1,0,1,7,0,0,0,0])",
                                 R"(/sensing/gnss/pose\"? is stale)", R"("pose":{"n":3,"un":0,"bad":0,"xy":[0.2)", R"("tracks":{"f":1,"un":0,"bad":0,"extra":0,"switch":0,"vehicle":[1,1],"bicycle":[0,0],"pedestrian":[0,0],"e":null})"}) {
        EXPECT_NE(text.find(expected), std::string::npos) << expected << " is not in " << text;
    }
}

/// A cycle stamps what it sends with the framework time of its step, not of the send: the work of the step itself must still be in the latency.
TEST_F(Probe, TheLatencyHasTheWorkOfTheNodeThatSends)
{
    hypha::Node node("soak_probe", SOAK_PROBE_CONFIG);
    {
        soak_probe::SoakProbe probe;
        probe.setup(node);
        using Grid = nav_msgs::OccupancyGrid;
        const hypha::backend::RawPublisherHandle publisher(
            "/perception/occupancy_grid_map/map", ros::message_traits::DataType<Grid>::value(), ros::message_traits::MD5Sum<Grid>::value(),
            ros::message_traits::Definition<Grid>::value(), hypha::backend::publisherOptions(false));
        ASSERT_TRUE(publisher.isValid());
        size_t     seen = 0;
        const auto subscriber = node.subscribe<Grid>(hypha::Topic{"/perception/occupancy_grid_map/map"}, [&](const Grid::ConstPtr&) { ++seen; });
        ASSERT_TRUE(node.runFor(hypha::Duration::fromMillis(20)).ok());

        const hypha::Time          step = hypha::now() - hypha::Duration::fromSeconds(5.0);  // a step that began five seconds ago
        const hypha_msgs::RosTime  stamp = hypha::toRosTime(step);
        auto                       loan = publisher.loan(ros::serialization::serializationLength(Grid{}));
        ASSERT_TRUE(loan.has_value());
        std::fill_n(loan->data(), loan->size(), uint8_t{0});
        std::memcpy(loan->data() + 4, &stamp.secs, 4);
        std::memcpy(loan->data() + 8, &stamp.nsecs, 4);
        ASSERT_EQ(loan->setFrameworkSent(step), HYPHA_STATUS_OK);
        ASSERT_EQ(publisher.publishLoan(std::move(*loan)), HYPHA_STATUS_OK);
        while (seen == 0) {
            ASSERT_TRUE(node.runFor(hypha::Duration::fromMillis(10)).ok());
        }
        ASSERT_TRUE(node.runFor(hypha::Duration::fromMillis(10)).ok());
    }
    const std::string text = this->written();
    const std::string key = R"("/perception/occupancy_grid_map/map":[1,)";
    const size_t      at = text.find(key);
    ASSERT_NE(at, std::string::npos) << text;
    double gap = 0.0, p50 = 0.0;
    int    lost = -1;
    ASSERT_EQ(std::sscanf(text.c_str() + at + key.size(), "%lf,%d,%lf", &gap, &lost, &p50), 3) << text;
    EXPECT_GE(p50, 4900.0) << text;  // 5000 ms, less the width of a bin of the histogram
}

struct Refusal
{
    const char *line, *instead, *reason;
};

class ProbeConfig : public Probe, public ::testing::WithParamInterface<Refusal>
{
};

TEST_P(ProbeConfig, IsRefused)
{
    std::ifstream     shipped(SOAK_PROBE_CONFIG);
    std::stringstream text;
    text << shipped.rdbuf();
    std::string  config = text.str();
    const size_t at = config.find(GetParam().line);
    ASSERT_NE(at, std::string::npos);
    config.replace(at, std::string(GetParam().line).size(), GetParam().instead);
    std::ofstream(dir_ / "probe.toml") << config;
    const hypha::ConfigContext context((dir_ / "probe.toml").string());
    try {
        const soak_probe::SoakProbe probe;
        FAIL() << "accepted";
    } catch (const hypha::ConfigError& error) {
        EXPECT_NE(std::string(error.what()).find(GetParam().reason), std::string::npos) << error.what();
    }
}

INSTANTIATE_TEST_SUITE_P(Refused, ProbeConfig, ::testing::Values(
    Refusal{"\"nav_msgs/OccupancyGrid\"", "\"nav_msgs/Path\"", "no output of type nav_msgs/Path"},
    Refusal{"topic = \"/perception/occupancy_grid_map/map\"", "topic = \"/perception/obstacle_segmentation/pointcloud\"", "there twice"},
    Refusal{"nodes = \"${SOAK_NODES}\"", "nodes = \"a,b,a\"", "there twice"},
    Refusal{"nodes = \"${SOAK_NODES}\"", "nodes = \"a,,b\"", "empty name"},
    Refusal{"${SOAK_PERIOD_S}", "", "period_s"}, Refusal{"${SOAK_PERIOD_S}", "60s", "period_s"}, Refusal{"${SOAK_PERIOD_S}", "0", "period_s"},
    Refusal{"${SOAK_OUT}/probe.jsonl", "${SOAK_OUT}/none/probe.jsonl", "cannot write"}));

}  // namespace
