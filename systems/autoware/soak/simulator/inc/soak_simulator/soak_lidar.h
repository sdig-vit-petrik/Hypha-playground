#pragma once

/// @file
/// SoakLidar: the lidar of the vehicle in the World, as a cycle of its own, so that a cloud never delays the GNSS/INS (soak_simulator.h).
///
/// At `lidar.rate_hz`, both of the instant `lidar.delay_ms` before the step, which is their stamp: a cloud is sent after the turn that made it, and
/// the stack counts on that (it looks up the pose at the stamp of the cloud, which the localization must have sent by then):
///   out  cloud                  the lidar, in base_link, as PointXYZIRC
///   out  truth_objects          the things that have `lidar.visible_points` points or more in that cloud, in the map: the vehicles and the people
///                               with their class, what stands there as UNKNOWN, which the monitor takes for what may be tracked and need not be.
///                               The id of a thing is always the same.

#include "soak_simulator/lidar.h"
#include "soak_simulator/world.h"

#include <hypha/hypha.h>

#include <autoware_perception_msgs/TrackedObjects.h>
#include <sensor_msgs/PointCloud2.h>

#include <cstdint>
#include <vector>

namespace soak_simulator {

class SoakLidar final : public hypha::CycleNode
{
    // Before the outputs, whose memory they are the measure of.
    World world_;
    Lidar lidar_;

  public:
    /// Reads the parameter file. @throws hypha::ConfigError for a value that is missing or that makes no road or no lidar.
    SoakLidar();

    Output<sensor_msgs::PointCloud2>                 cloud{*this, "cloud", maxPayloadDynamic(cloudBound())};
    Output<autoware_perception_msgs::TrackedObjects> truth_objects{*this, "truth_objects", maxPayloadDynamic(objectsBound())};

    void setup(hypha::Node&) override;
    hypha::State step(const hypha::CycleTime& time) override;

    const Scene& scene() const { return world_.scene; }

  private:
    /// Everything of a cloud but its size and its points.
    sensor_msgs::PointCloud2 cloudHead() const;
    /// The largest cloud and the largest set of objects of the scene, in bytes.
    uint64_t cloudBound() const;
    uint64_t objectsBound() const;

    Beat                     beat_;
    hypha::Duration          delay_;
    uint32_t                 visible_points_;
    sensor_msgs::PointCloud2 cloud_head_;

    // of the last cloud, kept for their memory: the boxes in base_link, the thing of each and the points on each, and the points on each thing
    std::vector<Box>         boxes_;
    std::vector<size_t>      owners_;
    std::vector<uint32_t>    hits_, thing_hits_;
};

}  // namespace soak_simulator
