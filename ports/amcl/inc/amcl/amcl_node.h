/*
 *  Copyright (c) 2008, Willow Garage, Inc.
 *  All rights reserved.
 *
 *  This library is free software; you can redistribute it and/or
 *  modify it under the terms of the GNU Lesser General Public
 *  License as published by the Free Software Foundation; either
 *  version 2.1 of the License, or (at your option) any later version.
 *
 *  This library is distributed in the hope that it will be useful,
 *  but WITHOUT ANY WARRANTY; without even the implied warranty of
 *  MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the GNU
 *  Lesser General Public License for more details.
 *
 *  You should have received a copy of the GNU Lesser General Public
 *  License along with this library; if not, write to the Free Software
 *  Foundation, Inc., 59 Temple Place, Suite 330, Boston, MA  02111-1307  USA
 *
 */

/* Author: Brian Gerkey */

#pragma once

/// @file
/// AmclNode: adaptive Monte Carlo localization, as one cycle that steps on each laser scan.
///
///   in   /scan                  sensor_msgs/LaserScan, the trigger. A scan waits, up to 100 of them,
///                               for the odom to base transform at its stamp, as tf2's message filter
///                               held it.
///   in   /initialpose           geometry_msgs/PoseWithCovarianceStamped, in the global frame.
///   in   /map                   nav_msgs/OccupancyGrid, with `use_map_topic`; otherwise the map is
///                               the answer of the service static_map (map_server), asked for at the
///                               start and again 0.5 s after a call that is refused or not answered in 5 s.
///   in   TF                     /tf and /tf_static, through a hypha::Transforms port.
///   out  /amcl_pose             geometry_msgs/PoseWithCovarianceStamped, latched.
///   out  /particlecloud         geometry_msgs/PoseArray, latched.
///   out  /tf                    the transform of map to odom, valid `transform_tolerance` past the scan.
///   out  /diagnostics           the standard deviation of the pose, against std_warn_level_*.
///   serves global_localization, request_nomotion_update (std_srvs/Empty) and set_map (nav_msgs/SetMap).
///   The services are request and reply topics (ports/request_reply).

#include <hypha/hypha.h>
#include <hypha/companions/cycle_timer.h>
#include <hypha/tf/transforms.h>
#include <hypha/diagnostic_updater.h>

#include <diagnostic_msgs/DiagnosticArray.h>
#include <geometry_msgs/PoseArray.h>
#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <nav_msgs/OccupancyGrid.h>
#include <nav_msgs/SetMap.h>
#include <sensor_msgs/LaserScan.h>
#include <std_srvs/Empty.h>
#include <tf2_msgs/TFMessage.h>

#include <deque>
#include <expected>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "amcl/map/map.h"
#include "amcl/pf/pf.h"
#include "amcl/sensors/amcl_laser.h"
#include "amcl/sensors/amcl_odom.h"
#include "amcl/transform.h"
#include "map_server_msgs/GetMap.h"
#include "request_reply/request_reply.h"

namespace amcl {

// Pose hypothesis
struct amcl_hyp_t
{
  // Total weight (weights sum to 1)
  double weight;

  // Mean of pose esimate
  pf_vector_t pf_pose_mean;

  // Covariance of pose estimate
  pf_matrix_t pf_pose_cov;
};

class AmclNode final : public hypha::CycleNode
{
public:
  /// Reads the parameter file. @throws hypha::ConfigError for a value out of range, or a model
  /// that upstream's list does not have.
  AmclNode();
  ~AmclNode() override;

  AmclNode(const AmclNode&) = delete;
  AmclNode& operator=(const AmclNode&) = delete;

  hypha::Arrivals<sensor_msgs::LaserScan>                      scan{*this, "scan"};
  hypha::Arrivals<geometry_msgs::PoseWithCovarianceStamped>    initialpose{*this, "initialpose", optionalTopic, advisory, unsupervised};
  hypha::Arrivals<nav_msgs::OccupancyGrid>                     map_topic{*this, "map", optionalTopic, advisory, unsupervised, perStep(2)};
  hypha::Transforms                                            transforms{*this};

  // A step processes at most kMaxScansPerStep scans, and sends at most that many of each.
  static constexpr uint32_t kMaxScansPerStep = 4;
  // A scan that waits for its transform looks for it again after this long.
  static constexpr hypha::Duration kTransformRetry = hypha::Duration::fromNanos(5'000'000);

  hypha::Output<tf2_msgs::TFMessage>                           tf;
  hypha::Output<geometry_msgs::PoseWithCovarianceStamped>      amcl_pose;
  hypha::Output<geometry_msgs::PoseArray>                      particlecloud;
  hypha::Output<diagnostic_msgs::DiagnosticArray>              diagnostics{*this, "diagnostics"};
  hypha::DiagnosticUpdater                                     diagnostic_updater_;

  request_reply::Server<std_srvs::Empty>         global_localization{*this, "global_localization"};
  request_reply::Server<std_srvs::Empty>         request_nomotion_update{*this, "request_nomotion_update"};
  request_reply::Server<nav_msgs::SetMap>        set_map{*this, "set_map"};
  request_reply::Client<map_server_msgs::GetMap> static_map{*this, "static_map"};

  hypha::State step(const hypha::CycleTime& time) override;

  /// The state of the filter, for the tests and the diagnostics.
  bool hasMap() const
  {
    return map_ != nullptr;
  }
  bool filterInitialized() const
  {
    return pf_init_;
  }
  const geometry_msgs::PoseWithCovarianceStamped& lastPublishedPose() const
  {
    return last_published_pose;
  }
  size_t pendingScans() const
  {
    return pending_.size();
  }
  int particleCount() const
  {
    return pf_ == nullptr ? 0 : pf_->sets[pf_->current_set].sample_count;
  }

private:
  /// What became of a scan that waited for its transform.
  enum class ScanResult
  {
    Done,        ///< processed or dropped for good
    WaitForTf,   ///< the transform of its stamp is not there yet
  };

  // Pose-generating function used to uniformly distribute particles over the map
  static pf_vector_t uniformPoseGenerator(void* arg);
  static std::vector<std::pair<int, int>> free_space_indices;

  // Callbacks
  void globalLocalizationCallback();
  void setMapCallback(const nav_msgs::SetMap::Request& req, nav_msgs::SetMap::Response& res);

  ScanResult laserReceived(const sensor_msgs::LaserScan& laser_scan, const hypha::CycleTime& time);
  void initialPoseReceived(const geometry_msgs::PoseWithCovarianceStamped& msg, const hypha::CycleTime& time);
  void handleInitialPoseMessage(const geometry_msgs::PoseWithCovarianceStamped& msg, const hypha::CycleTime& time);
  void handleMapMessage(const nav_msgs::OccupancyGrid& msg);
  void freeMapDependentMemory();
  map_t* convertMap(const nav_msgs::OccupancyGrid& map_msg);
  void updatePoseFromParameters();
  void applyInitialPose();
  void createFilterObjects();

  void requestMap(const hypha::CycleTime& time);
  void checkLaserReceived(const hypha::CycleTime& time);
  void processPending(const hypha::CycleTime& time);
  /// Asks for a step without a scan when a scan waits for its transform, or the map is still to come.
  void scheduleStep(const hypha::CycleTime& time);

  /// The transform of base_frame_id_ in odom_frame_id_ at @p stamp.
  std::expected<Transform, hypha::TransformError> getOdomTransform(hypha::Time stamp) const;

  void standardDeviationDiagnostics(hypha::DiagnosticStatusWrapper& diagnostic_status);

  void sendMapToOdom(const hypha_msgs::RosTime& stamp);

  // parameters
  std::string odom_frame_id_;
  std::string base_frame_id_;
  std::string global_frame_id_;

  bool use_map_topic_;
  bool first_map_only_;

  geometry_msgs::PoseWithCovarianceStamped last_published_pose;

  map_t* map_{nullptr};

  std::vector<std::unique_ptr<AMCLLaser>> lasers_;
  std::vector<bool>                       lasers_update_;
  std::map<std::string, int>              frame_to_laser_;

  // Particle filter
  pf_t*       pf_{nullptr};
  double      pf_err_, pf_z_;
  bool        pf_init_{false};
  pf_vector_t pf_odom_pose_{};
  double      d_thresh_, a_thresh_;
  int         resample_interval_;
  int         resample_count_{0};
  double      laser_min_range_;
  double      laser_max_range_;

  // Nomotion update control
  bool m_force_update{false};  // used to temporarily let amcl update samples even when no motion occurs...

  std::unique_ptr<AMCLOdom>  odom_;
  std::unique_ptr<AMCLLaser> laser_;

  // time for tolerance on the published transform,
  // basically defines how long a map->odom transform is good for
  hypha::Duration transform_tolerance_;

  Transform latest_tf_;  // odom to map
  bool      latest_tf_valid_{false};
  bool      sent_first_transform_{false};

  double std_warn_level_x_;
  double std_warn_level_y_;
  double std_warn_level_yaw_;

  std::unique_ptr<amcl_hyp_t> initial_pose_hyp_;
  bool                        first_map_received_{false};

  int    max_beams_, min_particles_, max_particles_;
  double alpha1_, alpha2_, alpha3_, alpha4_, alpha5_;
  double alpha_slow_, alpha_fast_;
  double z_hit_, z_short_, z_max_, z_rand_, sigma_hit_, lambda_short_;
  // beam skip related params
  bool           do_beamskip_;
  double         beam_skip_distance_, beam_skip_threshold_, beam_skip_error_threshold_;
  double         laser_likelihood_max_dist_;
  odom_model_t   odom_model_type_;
  double         init_pose_[3];
  double         init_cov_[3];
  laser_model_t  laser_model_type_;
  bool           tf_broadcast_;
  bool           force_update_after_initialpose_;
  bool           force_update_after_set_map_;
  bool           selective_resampling_;

  // the scans that wait for their transform, oldest first
  std::deque<sensor_msgs::LaserScan> pending_;
  // the map of static_map: the call in flight, and when to ask again
  std::optional<uint64_t> map_call_;           // the call of static_map in flight
  hypha::Time             map_call_deadline_;  // when it is given up
  hypha::Time             map_retry_at_;

  // 15 s without a laser scan is a warning
  hypha::Duration                       laser_check_interval_;
  hypha::companions::CycleTimer check_laser_timer_;
  std::optional<hypha::Time>            last_laser_received_ts_;
};

}  // namespace amcl
