#pragma once

// The limits of the services of the node. Every server and every client of these types declares
// them: include this header, so that either end may start first (Hypha cpp-api.md section 8.4).

#include <hypha/service.h>

#include <camera_control_msgs/SetBinning.h>
#include <camera_control_msgs/SetBrightness.h>
#include <camera_control_msgs/SetExposure.h>
#include <camera_control_msgs/SetGain.h>
#include <camera_control_msgs/SetGamma.h>
#include <camera_control_msgs/SetROI.h>
#include <camera_control_msgs/SetSleeping.h>
#include <arena_camera_msgs/SetCameraInfo.h>

namespace arena_camera::policies {

// A setter is answered by the worker between two grabs, and the camera may take up to 5 s to take a
// value (the retry loops of upstream), a brightness search 5 s more, so a call waits 20 s, not the 1 s
// of the default. Requests and responses are a few numbers, and a CameraInfo is below 1 KiB.
struct Setter
{
    static inline const hypha::ServicePolicy value{
        "arena_setter", 4, 2, 4096, 4096, hypha::Duration::fromSeconds(20.0)
    };
};

}  // namespace arena_camera::policies

template <>
struct hypha::ServicePolicyOf<camera_control_msgs::SetBinning> : arena_camera::policies::Setter
{
};
template <>
struct hypha::ServicePolicyOf<camera_control_msgs::SetROI> : arena_camera::policies::Setter
{
};
template <>
struct hypha::ServicePolicyOf<camera_control_msgs::SetExposure> : arena_camera::policies::Setter
{
};
template <>
struct hypha::ServicePolicyOf<camera_control_msgs::SetGain> : arena_camera::policies::Setter
{
};
template <>
struct hypha::ServicePolicyOf<camera_control_msgs::SetGamma> : arena_camera::policies::Setter
{
};
template <>
struct hypha::ServicePolicyOf<camera_control_msgs::SetBrightness> : arena_camera::policies::Setter
{
};
template <>
struct hypha::ServicePolicyOf<camera_control_msgs::SetSleeping> : arena_camera::policies::Setter
{
};
template <>
struct hypha::ServicePolicyOf<arena_camera_msgs::SetCameraInfo> : arena_camera::policies::Setter
{
};
