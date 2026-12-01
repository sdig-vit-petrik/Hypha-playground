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

// Hypha port of map_server: the process has one argument, the parameter file (TOML). The
// map file is the required key map_file. The ROS usage forms are in the upstream file.
#define USAGE "\nUSAGE: map_server <map_server.toml>\n" \
              "  map_server.toml: parameter file with the key map_file (the map.yaml)\n"

#include <cstdio>
#include <stdexcept>

#include <hypha/application_node.h>
#include <hypha/hypha.h>

#include "map_server/map_server_node.h"

int main(int argc, char **argv)
{
  const bool tooManyArguments = argc != 2;
  if (tooManyArguments)
  {
    std::fprintf(stderr, "%s", USAGE);
    return hypha::kExitUsage;
  }
  try
  {
    // Loaded first and alone: a file that is missing or does not parse is a configuration
    // fault, which a restart cannot fix.
    const hypha::ConfigContext configuration(argv[1]);
    const std::string fname = hypha::config().required<std::string>("map_file");
    // Simulated time went back (a backward seek, a loop of the bag): the run ends with ClockRewound, and the node and
    // the server are built again in this process, as hypha::runNode does.
    while (true)
    {
      hypha::Node node("map_server", argv[1]);
      // The deprecated two-argument interface has no hypha form: res is 0.0.
      MapServer ms(node, fname, 0.0);

      // runNode refuses a key nothing read; a custom main() checks it itself.
      const std::vector<std::string> unread = hypha::config().unreadKeys();
      if (!unread.empty())
      {
        HYPHA_LOG_ERROR("unread parameter(s): {}", unread.front());
        return hypha::kExitConfiguration;
      }

      const hypha::RunResult result = node.run();
      if (result.status() != hypha::Status::ClockRewound)
      {
        if (!result.ok())
        {
          HYPHA_LOG_ERROR("the run failed: {}", result.status().name());
          return hypha::kExitRuntime;
        }
        break;
      }
      HYPHA_LOG_INFO("simulated time went back; starting the node again in this process");
    }
    return hypha::kExitClean;
  }
  catch (const hypha::ConfigError& error)
  {
    HYPHA_LOG_ERROR("configuration refused: {}", error.what());
    return hypha::kExitConfiguration;
  }
  catch (const std::runtime_error& e)
  {
    HYPHA_LOG_ERROR("map_server exception: {}", e.what());
    return hypha::kExitRuntime;
  }
  catch (const std::exception& error)
  {
    HYPHA_LOG_ERROR("{}", error.what());
    return hypha::kExitRuntime;
  }
}
