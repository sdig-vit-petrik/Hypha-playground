/*
 * Copyright (c) 2008, Willow Garage, Inc.
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions are met:
 *
 *     * Redistributions of source code must retain the above copyright
 *       notice, this list of conditions and the following disclaimer.
 *     * Redistributions in binary form must reproduce the above copyright
 *       notice, this list of conditions and the following disclaimer in the
 *       documentation and/or other materials provided with the distribution.
 *     * Neither the name of the Willow Garage, Inc. nor the names of its
 *       contributors may be used to endorse or promote products derived from
 *       this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
 * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
 * ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR CONTRIBUTORS BE
 * LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
 * CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
 * SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
 * INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
 * CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
 * ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
 * POSSIBILITY OF SUCH DAMAGE.
 */

/* Author: Brian Gerkey */

// Hypha port: the class is a hypha::Node. Glue (ROS init, NodeHandle, advertise, advertiseService,
// param, ROS_* logging) is replaced; the logic keeps its lines. static_map and change_map are request
// and reply topics (ports/request_reply), served by the cycle of the node, which steps on each call and
// answers it with the callback of upstream. The map goes out, latched, in the step that follows a load:
// the first step is the ring of the bell in started().
// The class lives in this header so that test/rtest_map_server.cpp can drive it.

#pragma once

#include <stdio.h>
#include <stdlib.h>
#include <fstream>
#include <boost/filesystem.hpp>

#include <hypha/hypha.h>
#include <hypha_log/hypha_log.h>
#include "map_server/image_loader.h"
#include "map_server_msgs/GetMap.h"
#include "map_server_msgs/LoadMap.h"
#include "nav_msgs/MapMetaData.h"
#include "nav_msgs/OccupancyGrid.h"
#include "request_reply/request_reply.h"
#include "yaml-cpp/yaml.h"

HYPHA_LOG_MODULE_INIT("map_server")

#ifdef HAVE_YAMLCPP_GT_0_5_0
// The >> operator disappeared in yaml-cpp 0.5, so this function is
// added to provide support for code written under the yaml-cpp 0.3 API.
template<typename T>
void operator >> (const YAML::Node& node, T& i)
{
  i = node.as<T>();
}
#endif

class MapServer final : public hypha::Node
{
  public:
    /** Reads the parameters; the map is loaded in setup(), where the bus is. @p fname is the map of a test:
     *  without it the node loads the map of the key map_file. */
    explicit MapServer(const std::string& fname = {})
      : fname_(fname.empty() ? hypha::config().required<std::string>("map_file") : fname)
      , frame_id_(hypha::config().required<std::string>("frame_id"))
    {
    }

    /** Load the map. The deprecated two-argument interface of upstream has no hypha form (one argument
     *  per node): the node loads the map of the key map_file, as upstream did without a resolution. */
    void setup() override
    {
      if (!loadMapFromYaml(fname_))
      {
        throw hypha::ConfigError("hypha: map_server could not load the map " + fname_);
      }

      // The services: static_map returns a copy of the current map, change_map changes the published
      // map. The cycle steps on each call.
      setTrigger(get_map_service_.input);
      setTrigger(change_map_service_.input);
      // The first step publishes the latched map: started() rings.
      bell_ = addBell();
    }

    void started() override
    {
      (void)bell_.ring();
    }

    /** The step: the calls of the services are answered, and the map that a load made goes out, latched. */
    void step(const hypha::CycleTime&) override
    {
      for (auto& request : get_map_service_.requests()) onGetMapRequest(request);
      for (auto& request : change_map_service_.requests()) onChangeMapRequest(request);
      publishMap();
    }

  private:
    /** The map goes out once for the loads of a step. */
    void publishMap()
    {
      if (!map_pending_) return;
      map_pending_ = false;
      metadata_pub_.send( meta_data_message_ );
      map_pub_.send( map_resp_.map );
    }

    // Latched outputs: a late subscriber gets the last map.
    Output<nav_msgs::OccupancyGrid>                      map_pub_{*this, "map", latched};
    Output<nav_msgs::MapMetaData>                        metadata_pub_{*this, "map_metadata", latched};
    request_reply::Server<map_server_msgs::GetMap>       get_map_service_{*this, "static_map"};
    request_reply::Server<map_server_msgs::LoadMap>      change_map_service_{*this, "change_map"};
    hypha::Bell bell_;
    bool map_pending_ = false;
    std::string fname_;
    std::string frame_id_;

    /** Callback invoked when someone requests our service */
    bool mapCallback(map_server_msgs::GetMap::Request  &req,
                     map_server_msgs::GetMap::Response &res )
    {
      // request is empty; we ignore it

      // = operator is overloaded to make deep copy (tricky!)
      res = map_resp_;
      HYPHA_LOG_INFO("Sending map");

      return true;
    }

    /** Hypha glue: the handler of the service runs the callback of upstream and answers with its response. */
    void onGetMapRequest(request_reply::Pending<map_server_msgs::GetMap>& request)
    {
      map_server_msgs::GetMap::Request  req = *request;
      map_server_msgs::GetMap::Response res;
      mapCallback(req, res);
      request.reply(res);
    }

    /** Callback invoked when someone requests to change the map */
    bool changeMapCallback(map_server_msgs::LoadMap::Request  &request,
                           map_server_msgs::LoadMap::Response &response )
    {
      if (loadMapFromYaml(request.map_url))
      {
        response.result = response.RESULT_SUCCESS;
        HYPHA_LOG_INFO("Changed map to {}", request.map_url);
      }
      else
      {
        response.result = response.RESULT_UNDEFINED_FAILURE;
      }
      return true;
    }

    /** Hypha glue: the handler of the service runs the callback of upstream and answers with its response. */
    void onChangeMapRequest(request_reply::Pending<map_server_msgs::LoadMap>& request)
    {
      map_server_msgs::LoadMap::Request  req = *request;
      map_server_msgs::LoadMap::Response res;
      changeMapCallback(req, res);
      request.reply(res);
    }

    /** Load a map given all the values needed to understand it
     */
    bool loadMapFromValues(std::string map_file_name, double resolution,
                           int negate, double occ_th, double free_th,
                           double origin[3], MapMode mode)
    {
      HYPHA_LOG_INFO("Loading map from image \"{}\"", map_file_name);
      try {
        map_server::loadMapFromFile(&map_resp_, map_file_name.c_str(),
                                    resolution, negate, occ_th, free_th,
                                    origin, mode);
      } catch (std::runtime_error& e) {
        HYPHA_LOG_ERROR("{}", e.what());
        return false;
      }

      // To make sure get a consistent time in simulation
      map_resp_.map.info.map_load_time = hypha::toRosTime(hypha::now());
      map_resp_.map.header.frame_id = frame_id_;
      map_resp_.map.header.stamp = hypha::toRosTime(hypha::now());
      HYPHA_LOG_INFO("Read a {} X {} map @ {:.3f} m/cell",
               map_resp_.map.info.width,
               map_resp_.map.info.height,
               map_resp_.map.info.resolution);
      meta_data_message_ = map_resp_.map.info;

      // The step publishes the latched topics
      map_pending_ = true;
      return true;
    }

    /** Load a map using the deprecated method
     */
    bool loadMapFromParams(std::string map_file_name, double resolution)
    {
      int negate;
      double occ_th;
      double free_th;
      double origin[3];
      negate = hypha::config().optional<int>("negate", 0);
      occ_th = hypha::config().optional<double>("occupied_thresh", 0.65);
      free_th = hypha::config().optional<double>("free_thresh", 0.196);
      origin[0] = origin[1] = origin[2] = 0.0;
      return loadMapFromValues(map_file_name, resolution, negate, occ_th, free_th, origin, TRINARY);
    }

    /** Load a map given a path to a yaml file
     */
    bool loadMapFromYaml(std::string path_to_yaml)
    {
      std::string mapfname;
      MapMode mode;
      double res;
      int negate;
      double occ_th;
      double free_th;
      double origin[3];
      std::ifstream fin(path_to_yaml.c_str());
      if (fin.fail()) {
        HYPHA_LOG_ERROR("Map_server could not open {}.", path_to_yaml);
        return false;
      }
#ifdef HAVE_YAMLCPP_GT_0_5_0
      // The document loading process changed in yaml-cpp 0.5.
      YAML::Node doc = YAML::Load(fin);
#else
      YAML::Parser parser(fin);
      YAML::Node doc;
      parser.GetNextDocument(doc);
#endif
      try {
        doc["resolution"] >> res;
      } catch (YAML::InvalidScalar &) {
        HYPHA_LOG_ERROR("The map does not contain a resolution tag or it is invalid.");
        return false;
      }
      try {
        doc["negate"] >> negate;
      } catch (YAML::InvalidScalar &) {
        HYPHA_LOG_ERROR("The map does not contain a negate tag or it is invalid.");
        return false;
      }
      try {
        doc["occupied_thresh"] >> occ_th;
      } catch (YAML::InvalidScalar &) {
        HYPHA_LOG_ERROR("The map does not contain an occupied_thresh tag or it is invalid.");
        return false;
      }
      try {
        doc["free_thresh"] >> free_th;
      } catch (YAML::InvalidScalar &) {
        HYPHA_LOG_ERROR("The map does not contain a free_thresh tag or it is invalid.");
        return false;
      }
      try {
        std::string modeS = "";
        doc["mode"] >> modeS;

        if(modeS=="trinary")
          mode = TRINARY;
        else if(modeS=="scale")
          mode = SCALE;
        else if(modeS=="raw")
          mode = RAW;
        else{
          HYPHA_LOG_ERROR("Invalid mode tag \"{}\".", modeS);
          return false;
        }
      } catch (YAML::Exception &) {
        HYPHA_LOG_DEBUG("The map does not contain a mode tag or it is invalid... assuming Trinary");
        mode = TRINARY;
      }
      try {
        doc["origin"][0] >> origin[0];
        doc["origin"][1] >> origin[1];
        doc["origin"][2] >> origin[2];
      } catch (YAML::InvalidScalar &) {
        HYPHA_LOG_ERROR("The map does not contain an origin tag or it is invalid.");
        return false;
      }
      try {
        doc["image"] >> mapfname;
        // TODO: make this path-handling more robust
        if(mapfname.size() == 0)
        {
          HYPHA_LOG_ERROR("The image tag cannot be an empty string.");
          return false;
        }

        boost::filesystem::path mapfpath(mapfname);
        if (!mapfpath.is_absolute())
        {
          boost::filesystem::path dir(path_to_yaml);
          dir = dir.parent_path();
          mapfpath = dir / mapfpath;
          mapfname = mapfpath.string();
        }
      } catch (YAML::InvalidScalar &) {
        HYPHA_LOG_ERROR("The map does not contain an image tag or it is invalid.");
        return false;
      }
      return loadMapFromValues(mapfname, res, negate, occ_th, free_th, origin, mode);
    }

    /** The map data is cached here, to be sent out to service callers
     */
    nav_msgs::MapMetaData meta_data_message_;
    map_server_msgs::GetMap::Response map_resp_;

    /*
    void metadataSubscriptionCallback(const SingleSubscriberPublisher& pub) // ROS 1 type: no hypha equivalent
    {
      pub.publish( meta_data_message_ );
    }
    */

};
