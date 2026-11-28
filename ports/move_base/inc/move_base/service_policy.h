#pragma once

// The limits of the services move_base serves. Every server and every client of a service declares
// them: include this header, so that either end may start first (Hypha cpp-api.md section 8.4).

#include <hypha/service.h>

#include <nav_msgs/GetPlan.h>

namespace move_base::policies {

// make_plan returns a path: a pose is about 100 bytes, so 64 KiB holds some 600 of them (the
// default bound of a service, 4 KiB, is some 40). One client at a time, as upstream's callers are.
struct MakePlan
{
  static inline const hypha::ServicePolicy value{
    "move_base_make_plan", 3, 1, 4096, 64 * 1024, hypha::Duration::fromSeconds(5.0)};
};

}  // namespace move_base::policies

template <>
struct hypha::ServicePolicyOf<nav_msgs::GetPlan> : move_base::policies::MakePlan
{
};
