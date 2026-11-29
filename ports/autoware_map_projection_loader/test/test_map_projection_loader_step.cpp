// The step without a bus: hypha::testing::StepHarness runs MapProjectionLoaderNode::step() with the shipped parameter file pointed at
// the upstream test data (test/data/, as the upstream node tests load them).

#include <hypha/hypha.h>
#include <hypha/testing.h>

#include "autoware_map_projection_loader/map_projection_loader_node.h"

#include <gtest/gtest.h>

#include <filesystem>
#include <fstream>
#include <sstream>
#include <string>

namespace {

using autoware_map_projection_loader::MapProjectionLoaderNode;
using Info = autoware_map_msgs::MapProjectorInfo;

hypha::CycleTime stepAt(int64_t nanos)
{
    hypha::CycleTime time;
    time.now = hypha::Time::fromNanos(nanos);
    time.stamp = hypha::toRosTime(time.now);
    return time;
}

std::string configFor(const std::string& data)
{
    std::ifstream shipped(LOADER_TEST_CONFIG);
    std::stringstream text;
    text << shipped.rdbuf();
    std::string content = text.str();
    const std::string key = "map_projector_info_path = \"map_projector_info.yaml\"";
    content.replace(content.find(key), key.size(), "map_projector_info_path = \"" + std::string(LOADER_TEST_DATA) + "/" + data + "\"");
    const std::filesystem::path path = std::filesystem::path(LOADER_TEST_DIR) / ("loader_" + data + ".toml");
    std::ofstream(path) << content;
    return path.string();
}

}  // namespace

TEST(MapProjectionLoaderStep, TheProjectionOfTheFileIsSentOnceLatched)
{
    hypha::ConfigContext        configuration(configFor("map_projector_info_mgrs.yaml"));
    MapProjectionLoaderNode     node;
    hypha::testing::StepHarness harness(node);
    harness.step(node, stepAt(1'000'000'000));
    const auto first = harness.sent(node.map_projector_info);
    ASSERT_EQ(first.size(), 1U);
    EXPECT_EQ(first[0].projector_type, Info::MGRS);
    EXPECT_EQ(first[0].projector_type, "MGRS");   // the constant is the text a ROS 2 publisher sends
    EXPECT_EQ(first[0].mgrs_grid, "54SUE");
    EXPECT_FLOAT_EQ(first[0].scale_factor, 0.9996F);
    harness.step(node, stepAt(2'000'000'000));
    EXPECT_TRUE(harness.sent(node.map_projector_info).empty());
}

TEST(MapProjectionLoaderStep, EachTypeOfTheUpstreamTestDataLoads)
{
    for (const auto& [file, type] : {std::pair<std::string, std::string>{"map_projector_info_local.yaml", "Local"},
                                     {"map_projector_info_local_cartesian_utm.yaml", "LocalCartesianUTM"},
                                     {"map_projector_info_transverse_mercator.yaml", "TransverseMercator"}}) {
        hypha::ConfigContext    configuration(configFor(file));
        MapProjectionLoaderNode node;
        EXPECT_EQ(node.info().projector_type, type) << file;
    }
}

TEST(MapProjectionLoaderStep, AFileThatIsMissingStopsTheNodeFromStarting)
{
    hypha::ConfigContext configuration(configFor("no_such_file.yaml"));
    EXPECT_THROW(MapProjectionLoaderNode node, hypha::ConfigError);
}
