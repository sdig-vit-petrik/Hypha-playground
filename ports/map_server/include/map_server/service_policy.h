#pragma once

// The limits of static_map. Every server and every client of the service declares them: include this
// header, so that either end may start first (Hypha cpp-api.md section 8.4).

#include <hypha/service.h>

#include "map_server_msgs/GetMap.h"

namespace map_server::policies {

// The response of static_map is the map. The default bound of a service is 4 KiB, which is a map of
// 64 x 64 cells; a map of 2000 x 2000 cells (4,000,000 bytes, 100 m at 0.05 m) fits in 4 MiB. Each client
// slot of a server (with the three of the tools) holds two calls' chunks of three kinds of this size
// (native-services.md section 6), so the bound is what a map costs in shared memory: 36 x 4 MiB with
// three clients, and every client's log of its calls, /static_map/calls, reserves 26 more. A map above
// the bound is refused with its size, and every client of the map has it on the latched topic /map,
// which is what Hypha's migration guide says a map is for.
inline constexpr uint64_t kStaticMapBytes = 4ULL * 1024 * 1024;

struct StaticMap
{
    static inline const hypha::ServicePolicy value{
        "map_server_static_map", 3, 1, 4096, kStaticMapBytes, hypha::Duration::fromSeconds(5.0)
    };
};

}  // namespace map_server::policies

template <>
struct hypha::ServicePolicyOf<map_server_msgs::GetMap> : map_server::policies::StaticMap
{
};
