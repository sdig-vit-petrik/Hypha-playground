#pragma once

// The limits of the services amcl calls and serves. Every server and every client of a service
// declares them: include this header, so that either end may start first (Hypha cpp-api.md section 8.4).

#include <hypha/service.h>

#include <nav_msgs/SetMap.h>

#include "map_server_msgs/GetMap.h"

namespace amcl::policies {

// static_map: the policy of map_server (ports/map_server/include/map_server/service_policy.h), the
// same name and the same limits: a client of the service must declare what its server declared. A
// map of 2000 x 2000 cells (4,000,000 bytes) fits; a larger one is refused with its size by the
// server, and then amcl takes it from the latched /map (`use_map_topic`).
inline constexpr uint64_t kMapBytes = 4ULL * 1024 * 1024;

struct StaticMap
{
  static inline const hypha::ServicePolicy value{
    "map_server_static_map", 3, 1, 4096, kMapBytes, hypha::Duration::fromSeconds(5.0)};
};

// set_map carries a map in its request: the default bound of a service is 4 KiB, a map of 64 x 64
// cells. One client, as upstream's callers are one (a tool, or a map loader).
struct SetMap
{
  static inline const hypha::ServicePolicy value{
    "amcl_set_map", 3, 1, kMapBytes, 4096, hypha::Duration::fromSeconds(5.0)};
};

}  // namespace amcl::policies

template <>
struct hypha::ServicePolicyOf<map_server_msgs::GetMap> : amcl::policies::StaticMap
{
};

template <>
struct hypha::ServicePolicyOf<nav_msgs::SetMap> : amcl::policies::SetMap
{
};
