// Re-expression of the upstream rostest (test/rtest.cpp) as a hypha test. The rostest started
// map_server beside a client in ROS; here MapServer runs on its own hypha::Node in this process
// and the client is a second Node. The cases, values and expected results are those of rtest.cpp.
// Upstream waited for the server with a ROS service wait and spun the client for
// up to 5 s; here both nodes are run by runFor() until the answer or the topic arrives. The
// service static_map is called by a client of the second node, and change_map also from the shell with
// `hypha service call`.

#include <hypha/hypha.h>

#include "map_server/map_server_node.h"
#include "map_server_msgs/GetMap.h"
#include "map_server_msgs/LoadMap.h"
#include "nav_msgs/MapMetaData.h"
#include "nav_msgs/OccupancyGrid.h"
#include "test_constants.h"

#include <gtest/gtest.h>

#include <sys/wait.h>

#include <atomic>
#include <cstdint>
#include <cstdio>
#include <memory>
#include <optional>
#include <string>
#include <thread>

namespace {

using GetMap = map_server_msgs::GetMap;
using LoadMap = map_server_msgs::LoadMap;
using OccupancyGridMsg = nav_msgs::OccupancyGrid;
using MapMetaDataMsg = nav_msgs::MapMetaData;

constexpr int kTries = 100;                      // upstream: 20 tries of 0.25 s
const hypha::Duration kTick = hypha::Duration::fromMillis(50);

/// A named functor that keeps the newest message of a subscription in a slot of the fixture.
template <typename M>
struct Keep
{
    std::shared_ptr<const M>* slot;

    void operator()(const std::shared_ptr<const M>& message) const
    {
        *this->slot = message;
    }
};

class MapClientTest : public testing::Test
{
  protected:
    void SetUp() override
    {
        this->configuration = std::make_unique<hypha::ConfigContext>(MAP_SERVER_TEST_CONFIG);
        this->server = std::make_unique<hypha::Node>("map_server", MAP_SERVER_TEST_CONFIG);
        this->mapServer = std::make_unique<MapServer>(
            *this->server, std::string(MAP_SERVER_TEST_DIR) + "/testmap.yaml", 0.0);
        this->client = std::make_unique<hypha::Node>("map_client_test");

        this->mapSub = this->client->subscribe<OccupancyGridMsg>(
            hypha::Topic{"/map"}, Keep<OccupancyGridMsg>{&this->map});
        this->metadataSub = this->client->subscribe<MapMetaDataMsg>(
            hypha::Topic{"/map_metadata"}, Keep<MapMetaDataMsg>{&this->metadata});
        this->staticMap = this->client->serviceClient<GetMap>(hypha::Service{"/static_map"});
        this->changeMap = this->client->serviceClient<LoadMap>(hypha::Service{"/change_map"});
    }

    void TearDown() override
    {
        this->changeMap.reset();
        this->staticMap.reset();
        this->metadataSub.reset();
        this->mapSub.reset();
        this->client.reset();
        this->mapServer.reset();
        this->server.reset();
        this->configuration.reset();
    }

    /// Runs both nodes for one tick each. Returns false when a node's run failed.
    bool pumpOnce()
    {
        const hypha::RunResult serverRun = this->server->runFor(kTick);
        const hypha::RunResult clientRun = this->client->runFor(kTick);
        return serverRun.ok() && clientRun.ok();
    }

    /// Runs the nodes until @p done holds, for at most kTries ticks.
    template <typename Done>
    bool pumpUntil(Done done)
    {
        for (int i = 0; i < kTries && !done(); i++) {
            if (!this->pumpOnce()) {
                return false;
            }
        }
        return done();
    }

    /// Calls @p service with @p request (a client of the second node, as a ROS client calls) and runs the
    /// nodes until its outcome comes; no outcome in time is an empty result.
    template <typename Srv>
    std::optional<hypha::CallResult<Srv>> call(hypha::ServiceClient<Srv>& service, const typename Srv::Request& request)
    {
        std::optional<hypha::CallResult<Srv>> result;
        if (service.call(request, [&result](const hypha::CallResult<Srv>& outcome) { result = outcome; })
            != hypha::CallStatus::Sent) {
            return std::nullopt;
        }
        this->pumpUntil([&result] { return result.has_value(); });
        return result;
    }

    /// What `hypha service <arguments>` printed and its exit code: the shell calling the node, which is
    /// run here while the tool waits.
    struct ToolRun
    {
        std::string out;
        int         code = -1;
    };

    ToolRun tool(const std::string& arguments)
    {
        ToolRun           run;
        std::atomic<bool> done{false};
        std::thread       shell([&] {
            const std::string command = std::string(MAP_SERVER_HYPHA_TOOL) + " service " + arguments + " 2>&1";
            FILE*             pipe = popen(command.c_str(), "r");
            if (pipe != nullptr) {
                char buffer[4096];
                while (std::fgets(buffer, sizeof(buffer), pipe) != nullptr) {
                    run.out += buffer;
                }
                const int status = pclose(pipe);
                run.code = WIFEXITED(status) ? WEXITSTATUS(status) : -1;
            }
            done = true;
        });
        EXPECT_TRUE(this->pumpUntil([&done] { return done.load(); }));
        shell.join();
        return run;
    }

    std::unique_ptr<hypha::ConfigContext> configuration;
    std::unique_ptr<hypha::Node>          server;
    std::unique_ptr<MapServer>            mapServer;
    std::unique_ptr<hypha::Node>          client;

    std::shared_ptr<const OccupancyGridMsg> map;
    std::shared_ptr<const MapMetaDataMsg>   metadata;

    // The endpoints are reset in TearDown, before the nodes they belong to.
    std::optional<hypha::Subscriber<OccupancyGridMsg>> mapSub;
    std::optional<hypha::Subscriber<MapMetaDataMsg>>   metadataSub;
    std::optional<hypha::ServiceClient<GetMap>>        staticMap;
    std::optional<hypha::ServiceClient<LoadMap>>       changeMap;
};

}  // namespace

/* Try to retrieve the map via service, and compare to ground truth */
TEST_F(MapClientTest, call_service)
{
    const auto outcome = this->call(*this->staticMap, GetMap::Request{});
    ASSERT_TRUE(outcome.has_value());
    ASSERT_TRUE(outcome->ok()) << outcome->description();
    const GetMap::Response& resp = outcome->response();
    ASSERT_FLOAT_EQ(resp.map.info.resolution, g_valid_image_res);
    ASSERT_EQ(resp.map.info.width, g_valid_image_width);
    ASSERT_EQ(resp.map.info.height, g_valid_image_height);
    ASSERT_STREQ(resp.map.header.frame_id.c_str(), "map");
    for(unsigned int i=0; i < resp.map.info.width * resp.map.info.height; i++)
      ASSERT_EQ(g_valid_image_content[i], resp.map.data[i]);
}

/* Try to retrieve the map via topic, and compare to ground truth */
TEST_F(MapClientTest, subscribe_topic)
{
    ASSERT_TRUE(this->pumpUntil([this] { return this->map != nullptr; }));
    const OccupancyGridMsg& map = *this->map;
    ASSERT_FLOAT_EQ(map.info.resolution, g_valid_image_res);
    ASSERT_EQ(map.info.width, g_valid_image_width);
    ASSERT_EQ(map.info.height, g_valid_image_height);
    ASSERT_STREQ(map.header.frame_id.c_str(), "map");
    for(unsigned int i=0; i < map.info.width * map.info.height; i++)
      ASSERT_EQ(g_valid_image_content[i], map.data[i]);
}

/* Try to retrieve the metadata via topic, and compare to ground truth */
TEST_F(MapClientTest, subscribe_topic_metadata)
{
    ASSERT_TRUE(this->pumpUntil([this] { return this->metadata != nullptr; }));
    ASSERT_FLOAT_EQ(this->metadata->resolution, g_valid_image_res);
    ASSERT_EQ(this->metadata->width, g_valid_image_width);
    ASSERT_EQ(this->metadata->height, g_valid_image_height);
}

/* Change the map, retrieve the map via topic, and compare to ground truth */
TEST_F(MapClientTest, change_map)
{
    ASSERT_TRUE(this->pumpUntil([this] { return this->map != nullptr; }));

    // Now change the map
    this->map.reset();
    LoadMap::Request request;
    request.map_url = std::string(MAP_SERVER_TEST_DIR) + "/testmap2.yaml";
    auto outcome = this->call(*this->changeMap, request);
    ASSERT_TRUE(outcome.has_value());
    ASSERT_TRUE(outcome->ok()) << outcome->description();
    ASSERT_EQ(0u, outcome->response().result);
    ASSERT_TRUE(this->pumpUntil([this] { return this->map != nullptr; }));

    ASSERT_FLOAT_EQ(tmap2::g_valid_image_res, this->map->info.resolution);
    ASSERT_EQ(tmap2::g_valid_image_width, this->map->info.width);
    ASSERT_EQ(tmap2::g_valid_image_height, this->map->info.height);
    ASSERT_STREQ("map", this->map->header.frame_id.c_str());
    for(unsigned int i=0; i < this->map->info.width * this->map->info.height; i++)
      ASSERT_EQ(tmap2::g_valid_image_content[i], this->map->data[i]) << "idx:" << i;

    //Put the old map back so the next test isn't broken
    this->map.reset();
    request.map_url = std::string(MAP_SERVER_TEST_DIR) + "/testmap.yaml";
    outcome = this->call(*this->changeMap, request);
    ASSERT_TRUE(outcome.has_value());
    ASSERT_TRUE(outcome->ok()) << outcome->description();
    ASSERT_EQ(0u, outcome->response().result);
    ASSERT_TRUE(this->pumpUntil([this] { return this->map != nullptr; }));
}

/* A map that does not load is an answer, not an outcome that is lost: upstream's callback returns true
   with the undefined failure, and the map that was published stays. */
TEST_F(MapClientTest, change_map_to_a_map_that_is_not_there)
{
    ASSERT_TRUE(this->pumpUntil([this] { return this->map != nullptr; }));
    LoadMap::Request request;
    request.map_url = std::string(MAP_SERVER_TEST_DIR) + "/there_is_no_such_map.yaml";
    const auto outcome = this->call(*this->changeMap, request);
    ASSERT_TRUE(outcome.has_value());
    ASSERT_TRUE(outcome->ok()) << outcome->description();
    EXPECT_EQ(LoadMap::Response::RESULT_UNDEFINED_FAILURE, outcome->response().result);
    EXPECT_EQ(g_valid_image_width, this->map->info.width);
}

/* The shell calls change_map: `hypha service call` encodes a request of a type it was not built with,
   because the server registered the definitions of its .srv, and prints the response. */
TEST_F(MapClientTest, change_map_from_the_shell)
{
    ASSERT_TRUE(this->pumpUntil([this] { return this->map != nullptr; }));
    this->map.reset();
    const ToolRun change =
        this->tool("call /change_map 'map_url = \"" + std::string(MAP_SERVER_TEST_DIR) + "/testmap2.yaml\"'");
    EXPECT_EQ(change.code, 0) << change.out;
    EXPECT_NE(change.out.find("result = 0"), std::string::npos) << change.out;
    ASSERT_TRUE(this->pumpUntil([this] { return this->map != nullptr; }));
    EXPECT_EQ(tmap2::g_valid_image_width, this->map->info.width);

    const auto outcome = this->call(*this->staticMap, GetMap::Request{});
    ASSERT_TRUE(outcome.has_value());
    ASSERT_TRUE(outcome->ok()) << outcome->description();
    EXPECT_EQ(tmap2::g_valid_image_width, outcome->response().map.info.width);
}

/* The shell calls static_map. Hypha registers the definitions of a server's .srv only when both halves
   have fields (hypha_iceoryx2 schema.rs, write_service_schema: an empty half is no definition). GetMap has
   an empty request, so the tool answers "the server of '/static_map' registered no definitions" (exit 1),
   as it must for std_srvs/Trigger and Empty, which tools.md says are called without a body. Run with
   --gtest_also_run_disabled_tests to see whether a Hypha newer than integration/all 3733128 has it fixed. */
TEST_F(MapClientTest, DISABLED_call_static_map_from_the_shell)
{
    const ToolRun get = this->tool("call /static_map");
    EXPECT_EQ(get.code, 0) << get.out;
    EXPECT_NE(get.out.find("frame_id: \"map\""), std::string::npos) << get.out;
    EXPECT_NE(get.out.find("width: " + std::to_string(g_valid_image_width)), std::string::npos) << get.out;
    EXPECT_NE(get.out.find("height: " + std::to_string(g_valid_image_height)), std::string::npos) << get.out;
}
