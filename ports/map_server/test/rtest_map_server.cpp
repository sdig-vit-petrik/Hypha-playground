// Re-expression of the upstream rostest (test/rtest.cpp) as a hypha test. The rostest started
// map_server beside a client in ROS; here MapServer runs on its own hypha::Node in this process
// and the client is a second Node. The cases, values and expected results are those of rtest.cpp.
// Upstream waited for the server with a ROS service wait and spun the client for
// up to 5 s; here both nodes are run by runFor() until the reply or the topic arrives.

#include <hypha/hypha.h>

#include "map_server/map_server_node.h"
#include "map_server_msgs/GetMap.h"
#include "map_server_msgs/LoadMap.h"
#include "nav_msgs/MapMetaData.h"
#include "nav_msgs/OccupancyGrid.h"
#include "test_constants.h"

#include <gtest/gtest.h>

#include <cstdint>
#include <memory>
#include <optional>
#include <string>

namespace {

using GetMapRequest = map_server_msgs::GetMap::Request;
using GetMapReply = map_server_msgs::GetMap::Response;
using LoadMapRequest = map_server_msgs::LoadMap::Request;
using LoadMapReply = map_server_msgs::LoadMap::Response;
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
        this->staticReplySub = this->client->subscribe<GetMapReply>(
            hypha::Topic{"/static_map/reply"}, Keep<GetMapReply>{&this->staticReply});
        this->changeReplySub = this->client->subscribe<LoadMapReply>(
            hypha::Topic{"/change_map/reply"}, Keep<LoadMapReply>{&this->changeReply});
        this->staticRequestPub = this->client->advertise<GetMapRequest>(
            hypha::Topic{"/static_map/request"});
        this->changeRequestPub = this->client->advertise<LoadMapRequest>(
            hypha::Topic{"/change_map/request"});
    }

    void TearDown() override
    {
        this->changeRequestPub.reset();
        this->staticRequestPub.reset();
        this->changeReplySub.reset();
        this->staticReplySub.reset();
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

    std::unique_ptr<hypha::ConfigContext> configuration;
    std::unique_ptr<hypha::Node>          server;
    std::unique_ptr<MapServer>            mapServer;
    std::unique_ptr<hypha::Node>          client;

    std::shared_ptr<const OccupancyGridMsg> map;
    std::shared_ptr<const MapMetaDataMsg>   metadata;
    std::shared_ptr<const GetMapReply>      staticReply;
    std::shared_ptr<const LoadMapReply>     changeReply;

    // The endpoints are reset in TearDown, before the nodes they belong to.
    std::optional<hypha::Subscriber<OccupancyGridMsg>> mapSub;
    std::optional<hypha::Subscriber<MapMetaDataMsg>>   metadataSub;
    std::optional<hypha::Subscriber<GetMapReply>>      staticReplySub;
    std::optional<hypha::Subscriber<LoadMapReply>>     changeReplySub;
    std::optional<hypha::Publisher<GetMapRequest>>     staticRequestPub;
    std::optional<hypha::Publisher<LoadMapRequest>>    changeRequestPub;
};

}  // namespace

/* Try to retrieve the map via service, and compare to ground truth */
TEST_F(MapClientTest, call_service)
{
    GetMapRequest request;
    request.request_id = 1U;
    ASSERT_TRUE(this->staticRequestPub->publish(request));
    ASSERT_TRUE(this->pumpUntil([this] {
        return this->staticReply != nullptr && this->staticReply->request_id == 1U;
    }));
    const GetMapReply& resp = *this->staticReply;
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
    LoadMapRequest request;
    request.map_url = std::string(MAP_SERVER_TEST_DIR) + "/testmap2.yaml";
    request.request_id = 2U;
    ASSERT_TRUE(this->changeRequestPub->publish(request));
    ASSERT_TRUE(this->pumpUntil([this] {
        return this->changeReply != nullptr && this->changeReply->request_id == 2U;
    }));
    ASSERT_EQ(0u, this->changeReply->result);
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
    request.request_id = 3U;
    ASSERT_TRUE(this->changeRequestPub->publish(request));
    ASSERT_TRUE(this->pumpUntil([this] {
        return this->changeReply != nullptr && this->changeReply->request_id == 3U;
    }));
    ASSERT_EQ(0u, this->changeReply->result);
    ASSERT_TRUE(this->pumpUntil([this] { return this->map != nullptr; }));
}
