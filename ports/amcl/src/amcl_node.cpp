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

#include "amcl/amcl_node.h"

#include <hypha/companions/node_state.h>

#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <cmath>
#include <limits>

#include "portable_utils.hpp"

HYPHA_LOG_MODULE_INIT("amcl")

#define NEW_UNIFORM_SAMPLING 1

namespace amcl {

namespace {

namespace constraints = hypha::constraints;

double
normalize(double z)
{
  return atan2(sin(z), cos(z));
}
double
angle_diff(double a, double b)
{
  double d1, d2;
  a = normalize(a);
  b = normalize(b);
  d1 = a - b;
  d2 = 2 * M_PI - fabs(d1);
  if (d1 > 0)
    d2 *= -1.0;
  if (fabs(d1) < fabs(d2))
    return (d1);
  else
    return (d2);
}

/* This function is only useful to have the whole code work
 * with old rosbags that have trailing slashes for their frames
 */
inline std::string
stripSlash(const std::string& in)
{
  std::string out = in;
  if ((!in.empty()) && (in[0] == '/'))
    out.erase(0, 1);
  return out;
}

hypha::ConfigView
params()
{
  return hypha::config();
}

/// The bound of /particlecloud: a PoseArray of the most particles the filter may have.
uint64_t
particleCloudBound()
{
  const int64_t max_particles = params().optional<int64_t>("max_particles", 5000, constraints::range(0, 10000));
  geometry_msgs::PoseArray cloud;
  cloud.header.frame_id = params().optional<std::string>("global_frame_id", std::string("map"));
  cloud.poses.resize(static_cast<size_t>(max_particles));
  return hypha::serializedSize(cloud);
}

}  // namespace

std::vector<std::pair<int, int>> AmclNode::free_space_indices;

AmclNode::AmclNode()
  : tf(*this, "tf", hypha::perStep(kMaxScansPerStep)),
    amcl_pose(*this, "amcl_pose", hypha::latched, hypha::perStep(kMaxScansPerStep)),
    particlecloud(
      *this, "particlecloud", hypha::latched, hypha::perStep(kMaxScansPerStep),
      hypha::maxPayloadDynamic(particleCloudBound())),
    // each status is named `<node>: <task>`; a harness has no node to ask
    diagnostic_updater_(diagnostics, hypha::config("node").optional<std::string>("name", std::string("amcl"))),
    check_laser_timer_(hypha::Duration::fromSeconds(15.0))
{
  // Grab params off the parameter file
  const hypha::ConfigView p = params();
  const constraints::Number probability = constraints::range(0.0, 1.0);  // a probability, a weight or a mix
  use_map_topic_ = p.optional<bool>("use_map_topic", false);
  first_map_only_ = p.optional<bool>("first_map_only", false);

  laser_min_range_ = p.optional<double>("laser_min_range", -1.0, constraints::range(-1.0, 1000.0));
  laser_max_range_ = p.optional<double>("laser_max_range", -1.0, constraints::range(-1.0, 1000.0));
  max_beams_ = static_cast<int>(p.optional<int64_t>("laser_max_beams", 30, constraints::range(0, 250)));
  min_particles_ = static_cast<int>(p.optional<int64_t>("min_particles", 100, constraints::range(0, 1000)));
  max_particles_ = static_cast<int>(p.optional<int64_t>("max_particles", 5000, constraints::range(0, 10000)));
  pf_err_ = p.optional<double>("kld_err", 0.01, probability);
  pf_z_ = p.optional<double>("kld_z", 0.99, probability);
  alpha1_ = p.optional<double>("odom_alpha1", 0.2, constraints::range(0.0, 10.0));
  alpha2_ = p.optional<double>("odom_alpha2", 0.2, constraints::range(0.0, 10.0));
  alpha3_ = p.optional<double>("odom_alpha3", 0.2, constraints::range(0.0, 10.0));
  alpha4_ = p.optional<double>("odom_alpha4", 0.2, constraints::range(0.0, 10.0));
  alpha5_ = p.optional<double>("odom_alpha5", 0.2, constraints::range(0.0, 10.0));

  do_beamskip_ = p.optional<bool>("do_beamskip", false);
  beam_skip_distance_ = p.optional<double>("beam_skip_distance", 0.5, constraints::range(0.0, 2.0));
  beam_skip_threshold_ = p.optional<double>("beam_skip_threshold", 0.3, probability);
  beam_skip_error_threshold_ = p.optional<double>("beam_skip_error_threshold", 0.9, probability);

  z_hit_ = p.optional<double>("laser_z_hit", 0.95, probability);
  z_short_ = p.optional<double>("laser_z_short", 0.1, probability);
  z_max_ = p.optional<double>("laser_z_max", 0.05, probability);
  z_rand_ = p.optional<double>("laser_z_rand", 0.05, probability);
  sigma_hit_ = p.optional<double>("laser_sigma_hit", 0.2, constraints::range(0.0, 10.0));
  lambda_short_ = p.optional<double>("laser_lambda_short", 0.1, constraints::range(0.0, 10.0));
  laser_likelihood_max_dist_ = p.optional<double>("laser_likelihood_max_dist", 2.0, constraints::range(0.0, 20.0));
  const std::string laser_model = p.optional<std::string>("laser_model_type", std::string("likelihood_field"));
  if (laser_model == "beam")
    laser_model_type_ = LASER_MODEL_BEAM;
  else if (laser_model == "likelihood_field")
    laser_model_type_ = LASER_MODEL_LIKELIHOOD_FIELD;
  else if (laser_model == "likelihood_field_prob")
    laser_model_type_ = LASER_MODEL_LIKELIHOOD_FIELD_PROB;
  else
    throw hypha::ConfigError(
      "amcl: laser_model_type \"" + laser_model + "\" is none of beam, likelihood_field, likelihood_field_prob");

  const std::string odom_model = p.optional<std::string>("odom_model_type", std::string("diff"));
  if (odom_model == "diff")
    odom_model_type_ = ODOM_MODEL_DIFF;
  else if (odom_model == "omni")
    odom_model_type_ = ODOM_MODEL_OMNI;
  else if (odom_model == "diff-corrected")
    odom_model_type_ = ODOM_MODEL_DIFF_CORRECTED;
  else if (odom_model == "omni-corrected")
    odom_model_type_ = ODOM_MODEL_OMNI_CORRECTED;
  else
    throw hypha::ConfigError(
      "amcl: odom_model_type \"" + odom_model + "\" is none of diff, omni, diff-corrected, omni-corrected");

  d_thresh_ = p.optional<double>("update_min_d", 0.2, constraints::range(0.0, 5.0));
  a_thresh_ = p.optional<double>("update_min_a", M_PI / 6.0, constraints::range(0.0, 2 * M_PI));
  odom_frame_id_ = stripSlash(p.optional<std::string>("odom_frame_id", std::string("odom")));
  base_frame_id_ = stripSlash(p.optional<std::string>("base_frame_id", std::string("base_link")));
  global_frame_id_ = stripSlash(p.optional<std::string>("global_frame_id", std::string("map")));
  resample_interval_ = static_cast<int>(p.optional<int64_t>("resample_interval", 2, constraints::range(1, 20)));
  selective_resampling_ = p.optional<bool>("selective_resampling", false);
  transform_tolerance_ = hypha::Duration::fromSeconds(p.optional<double>("transform_tolerance", 0.1, constraints::range(0.0, 2.0)));
  alpha_slow_ = p.optional<double>("recovery_alpha_slow", 0.001, constraints::range(0.0, 0.5));
  alpha_fast_ = p.optional<double>("recovery_alpha_fast", 0.1, probability);
  tf_broadcast_ = p.optional<bool>("tf_broadcast", true);
  force_update_after_initialpose_ = p.optional<bool>("force_update_after_initialpose", false);
  force_update_after_set_map_ = p.optional<bool>("force_update_after_set_map", false);

  // For diagnostics
  std_warn_level_x_ = p.optional<double>("std_warn_level_x", 0.2, constraints::positive());
  std_warn_level_y_ = p.optional<double>("std_warn_level_y", 0.2, constraints::positive());
  std_warn_level_yaw_ = p.optional<double>("std_warn_level_yaw", 0.1, constraints::positive());

  // The sequence of the particle filter's random numbers: one process, one seed.
  srand48(p.optional<int64_t>("random_seed", 0));

  if (min_particles_ > max_particles_) {
    HYPHA_LOG_WARN(
      "You've set min_particles to be greater than max particles, this isn't allowed so they'll be set to be "
      "equal.");
    max_particles_ = min_particles_;
  }

  updatePoseFromParameters();

  // the first scan, or the 15 s without one, is judged by the steps: the cycle falls back to one when the scans stop
  this->setTrigger(scan);

  diagnostic_updater_.setHardwareID("None");
  diagnostic_updater_.add("Standard deviation", this, &AmclNode::standardDeviationDiagnostics);
  laser_check_interval_ = hypha::Duration::fromSeconds(15.0);
}

AmclNode::~AmclNode()
{
  freeMapDependentMemory();
}

void
AmclNode::updatePoseFromParameters()
{
  const hypha::ConfigView p = params();
  init_pose_[0] = p.optional<double>("initial_pose_x", 0.0);
  init_pose_[1] = p.optional<double>("initial_pose_y", 0.0);
  init_pose_[2] = p.optional<double>("initial_pose_a", 0.0);
  init_cov_[0] = p.optional<double>("initial_cov_xx", 0.5 * 0.5);
  init_cov_[1] = p.optional<double>("initial_cov_yy", 0.5 * 0.5);
  init_cov_[2] = p.optional<double>("initial_cov_aa", (M_PI / 12.0) * (M_PI / 12.0));
}

void
AmclNode::checkLaserReceived(const hypha::CycleTime& time)
{
  const hypha::Duration d = time.now - last_laser_received_ts_.value_or(hypha::Time{});
  if (d > laser_check_interval_) {
    HYPHA_LOG_WARN(
      "No laser scan received (and thus no pose updates have been published) for {} seconds.  Verify that data is "
      "being published on the scan topic.",
      d.nanos() * 1e-9);
  }
}

void
AmclNode::requestMap(const hypha::CycleTime& time)
{
  if (use_map_topic_) {
    return;
  }
  // get map via RPC: one call at a time; one that is refused, or not answered in 5 s, again 0.5 s later
  if (map_call_) {
    if (const auto reply = static_map.reply(*map_call_)) {
      map_call_.reset();
      if (reply->ok()) {
        handleMapMessage(reply->response.map);
      } else {
        HYPHA_LOG_WARN("Request for map failed ({}); trying again...", reply->error);
        map_retry_at_ = time.now + hypha::Duration::fromSeconds(0.5);
      }
    } else if (time.now >= map_call_deadline_) {
      HYPHA_LOG_WARN("Request for map not answered; trying again...");
      map_call_.reset();
      map_retry_at_ = time.now + hypha::Duration::fromSeconds(0.5);
    }
    return;
  }
  if (map_ == nullptr && time.now >= map_retry_at_) {
    HYPHA_LOG_INFO("Requesting the map...");
    map_call_ = static_map.call(map_server_msgs::GetMap::Request{});
    map_call_deadline_ = time.now + hypha::Duration::fromSeconds(5.0);
  }
}

void
AmclNode::handleMapMessage(const nav_msgs::OccupancyGrid& msg)
{
  HYPHA_LOG_INFO("Received a {} X {} map @ {:.3f} m/pix", msg.info.width, msg.info.height, msg.info.resolution);

  if (msg.header.frame_id != global_frame_id_)
    HYPHA_LOG_WARN(
      "Frame_id of map received:'{}' doesn't match global_frame_id:'{}'. This could cause issues with reading "
      "published topics",
      msg.header.frame_id, global_frame_id_);

  if (msg.data.size() != static_cast<size_t>(msg.info.width) * msg.info.height || !(msg.info.resolution > 0.0F)) {
    HYPHA_LOG_ERROR("The map has {} cells for {} x {} at {} m: ignored", msg.data.size(), msg.info.width, msg.info.height, msg.info.resolution);
    return;
  }

  freeMapDependentMemory();
  // Clear queued laser objects because they hold pointers to the existing
  // map, #5202.
  lasers_.clear();
  lasers_update_.clear();
  frame_to_laser_.clear();

  map_ = convertMap(msg);

#if NEW_UNIFORM_SAMPLING
  // Index of free space
  free_space_indices.resize(0);
  for (int i = 0; i < map_->size_x; i++)
    for (int j = 0; j < map_->size_y; j++)
      if (map_->cells[MAP_INDEX(map_, i, j)].occ_state == -1)
        free_space_indices.push_back(std::make_pair(i, j));
#endif
  // Create the particle filter
  pf_ = pf_alloc(
    min_particles_, max_particles_, alpha_slow_, alpha_fast_, (pf_init_model_fn_t)AmclNode::uniformPoseGenerator,
    (void*)map_);
  pf_set_selective_resampling(pf_, selective_resampling_);
  pf_->pop_err = pf_err_;
  pf_->pop_z = pf_z_;

  // Initialize the filter
  updatePoseFromParameters();
  pf_vector_t pf_init_pose_mean = pf_vector_zero();
  pf_init_pose_mean.v[0] = init_pose_[0];
  pf_init_pose_mean.v[1] = init_pose_[1];
  pf_init_pose_mean.v[2] = init_pose_[2];
  pf_matrix_t pf_init_pose_cov = pf_matrix_zero();
  pf_init_pose_cov.m[0][0] = init_cov_[0];
  pf_init_pose_cov.m[1][1] = init_cov_[1];
  pf_init_pose_cov.m[2][2] = init_cov_[2];
  pf_init(pf_, pf_init_pose_mean, pf_init_pose_cov);
  pf_init_ = false;

  createFilterObjects();

  // In case the initial pose message arrived before the first map,
  // try to apply the initial pose now that the map has arrived.
  applyInitialPose();
}

/// The sensor objects of the filter: odometry and the laser, over the current map.
void
AmclNode::createFilterObjects()
{
  // Odometry
  odom_ = std::make_unique<AMCLOdom>();
  odom_->SetModel(odom_model_type_, alpha1_, alpha2_, alpha3_, alpha4_, alpha5_);
  // Laser
  laser_ = std::make_unique<AMCLLaser>(max_beams_, map_);
  if (laser_model_type_ == LASER_MODEL_BEAM)
    laser_->SetModelBeam(z_hit_, z_short_, z_max_, z_rand_, sigma_hit_, lambda_short_, 0.0);
  else if (laser_model_type_ == LASER_MODEL_LIKELIHOOD_FIELD_PROB) {
    HYPHA_LOG_INFO("Initializing likelihood field model; this can take some time on large maps...");
    laser_->SetModelLikelihoodFieldProb(
      z_hit_, z_rand_, sigma_hit_, laser_likelihood_max_dist_, do_beamskip_, beam_skip_distance_,
      beam_skip_threshold_, beam_skip_error_threshold_);
    HYPHA_LOG_INFO("Done initializing likelihood field model with probabilities.");
  } else {
    HYPHA_LOG_INFO("Initializing likelihood field model; this can take some time on large maps...");
    laser_->SetModelLikelihoodField(z_hit_, z_rand_, sigma_hit_, laser_likelihood_max_dist_);
    HYPHA_LOG_INFO("Done initializing likelihood field model.");
  }
}

void
AmclNode::freeMapDependentMemory()
{
  if (map_ != nullptr) {
    map_free(map_);
    map_ = nullptr;
  }
  if (pf_ != nullptr) {
    pf_free(pf_);
    pf_ = nullptr;
  }
  odom_.reset();
  laser_.reset();
}

/**
 * Convert an OccupancyGrid map message into the internal
 * representation. This allocates a map_t and returns it.
 */
map_t*
AmclNode::convertMap(const nav_msgs::OccupancyGrid& map_msg)
{
  map_t* map = map_alloc();

  map->size_x = map_msg.info.width;
  map->size_y = map_msg.info.height;
  map->scale = map_msg.info.resolution;
  map->origin_x = map_msg.info.origin.position.x + (map->size_x / 2) * map->scale;
  map->origin_y = map_msg.info.origin.position.y + (map->size_y / 2) * map->scale;
  // Convert to player format
  map->cells = (map_cell_t*)malloc(sizeof(map_cell_t) * map->size_x * map->size_y);
  for (int i = 0; i < map->size_x * map->size_y; i++) {
    if (map_msg.data[i] == 0)
      map->cells[i].occ_state = -1;
    else if (map_msg.data[i] == 100)
      map->cells[i].occ_state = +1;
    else
      map->cells[i].occ_state = 0;
  }

  return map;
}

std::expected<Transform, hypha::TransformError>
AmclNode::getOdomTransform(hypha::Time stamp) const
{
  // Get the robot's pose: the transform of the base in the odom frame at the time of the scan
  const auto found = transforms.lookup(odom_frame_id_, base_frame_id_, stamp);
  if (!found) {
    return std::unexpected(found.error());
  }
  return Transform::fromMsg(found->transform);
}

pf_vector_t
AmclNode::uniformPoseGenerator(void* arg)
{
  map_t* map = (map_t*)arg;
#if NEW_UNIFORM_SAMPLING
  unsigned int rand_index = drand48() * free_space_indices.size();
  std::pair<int, int> free_point = free_space_indices[rand_index];
  pf_vector_t p;
  p.v[0] = MAP_WXGX(map, free_point.first);
  p.v[1] = MAP_WYGY(map, free_point.second);
  p.v[2] = drand48() * 2 * M_PI - M_PI;
#else
  double min_x, max_x, min_y, max_y;

  min_x = (map->size_x * map->scale) / 2.0 - map->origin_x;
  max_x = (map->size_x * map->scale) / 2.0 + map->origin_x;
  min_y = (map->size_y * map->scale) / 2.0 - map->origin_y;
  max_y = (map->size_y * map->scale) / 2.0 + map->origin_y;

  pf_vector_t p;

  for (;;) {
    p.v[0] = min_x + drand48() * (max_x - min_x);
    p.v[1] = min_y + drand48() * (max_y - min_y);
    p.v[2] = drand48() * 2 * M_PI - M_PI;
    // Check that it's a free cell
    int i, j;
    i = MAP_GXWX(map, p.v[0]);
    j = MAP_GYWY(map, p.v[1]);
    if (MAP_VALID(map, i, j) && (map->cells[MAP_INDEX(map, i, j)].occ_state == -1))
      break;
  }
#endif
  return p;
}

void
AmclNode::globalLocalizationCallback()
{
  if (map_ == nullptr) {
    return;
  }
  HYPHA_LOG_INFO("Initializing with uniform distribution");
  pf_init_model(pf_, (pf_init_model_fn_t)AmclNode::uniformPoseGenerator, (void*)map_);
  HYPHA_LOG_INFO("Global initialisation done!");
  pf_init_ = false;
}

void
AmclNode::setMapCallback(const nav_msgs::SetMap::Request& req, nav_msgs::SetMap::Response& res)
{
  handleMapMessage(req.map);
  res.success = true;
}

AmclNode::ScanResult
AmclNode::laserReceived(const sensor_msgs::LaserScan& laser_scan, const hypha::CycleTime& time)
{
  std::string laser_scan_frame_id = stripSlash(laser_scan.header.frame_id);
  const std::optional<hypha::Time> stamp = hypha::fromRosTime(laser_scan.header.stamp);
  if (!stamp.has_value()) {
    HYPHA_LOG_WARN("A laser scan with a stamp that is no time is ignored");
    return ScanResult::Done;
  }
  last_laser_received_ts_ = time.now;
  if (map_ == nullptr) {
    return ScanResult::Done;
  }

  // Where was the robot when this scan was taken? The scan waits for the transform of its stamp, as
  // it waited in the message filter of tf2.
  const auto odom_pose = getOdomTransform(*stamp);
  if (!odom_pose.has_value()) {
    switch (odom_pose.error()) {
      case hypha::TransformError::AfterBuffer:
      case hypha::TransformError::UnknownFrame:
      case hypha::TransformError::NotConnected:
        return ScanResult::WaitForTf;
      default:
        HYPHA_LOG_WARN_THROTTLE(
          5.0, "Failed to compute odom pose, skipping scan ({})", std::string(hypha::name(odom_pose.error())));
        return ScanResult::Done;
    }
  }

  int laser_index = -1;

  // Do we have the base->base_laser Tx yet?
  std::optional<Transform> base_to_laser;
  if (frame_to_laser_.find(laser_scan_frame_id) == frame_to_laser_.end()) {
    const auto found = transforms.lookupLatest(base_frame_id_, laser_scan_frame_id);
    if (!found) {
      HYPHA_LOG_ERROR_THROTTLE(
        5.0, "Couldn't transform from {} to {} ({})", laser_scan_frame_id, base_frame_id_,
        std::string(hypha::name(found.error())));
      return ScanResult::Done;
    }
    base_to_laser = Transform::fromMsg(found->transform);

    lasers_.push_back(std::make_unique<AMCLLaser>(*laser_));
    lasers_update_.push_back(true);
    laser_index = static_cast<int>(frame_to_laser_.size());

    pf_vector_t laser_pose_v;
    laser_pose_v.v[0] = base_to_laser->origin().x;
    laser_pose_v.v[1] = base_to_laser->origin().y;
    // laser mounting angle gets computed later -> set to 0 here!
    laser_pose_v.v[2] = 0;
    lasers_[laser_index]->SetLaserPose(laser_pose_v);

    frame_to_laser_[laser_scan_frame_id] = laser_index;
  } else {
    // we have the laser pose, retrieve laser index
    laser_index = frame_to_laser_[laser_scan_frame_id];
  }

  pf_vector_t pose;
  pose.v[0] = odom_pose->origin().x;
  pose.v[1] = odom_pose->origin().y;
  pose.v[2] = odom_pose->yaw();

  pf_vector_t delta = pf_vector_zero();

  if (pf_init_) {
    // Compute change in pose
    // delta = pf_vector_coord_sub(pose, pf_odom_pose_);
    delta.v[0] = pose.v[0] - pf_odom_pose_.v[0];
    delta.v[1] = pose.v[1] - pf_odom_pose_.v[1];
    delta.v[2] = angle_diff(pose.v[2], pf_odom_pose_.v[2]);

    // See if we should update the filter
    bool update = fabs(delta.v[0]) > d_thresh_ || fabs(delta.v[1]) > d_thresh_ || fabs(delta.v[2]) > a_thresh_;
    update = update || m_force_update;
    m_force_update = false;

    // Set the laser update flags
    if (update)
      for (unsigned int i = 0; i < lasers_update_.size(); i++)
        lasers_update_[i] = true;
  }

  bool force_publication = false;
  if (!pf_init_) {
    // Pose at last filter update
    pf_odom_pose_ = pose;

    // Filter is now initialized
    pf_init_ = true;

    // Should update sensor data
    for (unsigned int i = 0; i < lasers_update_.size(); i++)
      lasers_update_[i] = true;

    force_publication = true;

    resample_count_ = 0;
  }
  // If the robot has moved, update the filter
  else if (pf_init_ && lasers_update_[laser_index]) {
    AMCLOdomData odata;
    odata.pose = pose;
    // HACK
    // Modify the delta in the action data so the filter gets
    // updated correctly
    odata.delta = delta;

    // Use the action data to update the filter
    odom_->UpdateAction(pf_, (AMCLSensorData*)&odata);
  }

  bool resampled = false;
  // If the robot has moved, update the filter
  if (lasers_update_[laser_index]) {
    AMCLLaserData ldata;
    ldata.sensor = lasers_[laser_index].get();
    ldata.range_count = laser_scan.ranges.size();

    // To account for lasers that are mounted upside-down, we determine the
    // min, max, and increment angles of the laser in the base frame.
    //
    // Construct min and max angles of laser, in the base_link frame.
    if (!base_to_laser.has_value()) {
      const auto found = transforms.lookupLatest(base_frame_id_, laser_scan_frame_id);
      if (!found) {
        HYPHA_LOG_WARN_THROTTLE(5.0, "Unable to transform min/max laser angles into base frame");
        return ScanResult::Done;
      }
      base_to_laser = Transform::fromMsg(found->transform);
    }
    const double angle_min =
      (*base_to_laser * Transform::fromPlanar(0.0, 0.0, laser_scan.angle_min)).yaw();
    double angle_increment =
      (*base_to_laser * Transform::fromPlanar(0.0, 0.0, laser_scan.angle_min + laser_scan.angle_increment)).yaw() -
      angle_min;

    // wrapping angle to [-pi .. pi]
    angle_increment = fmod(angle_increment + 5 * M_PI, 2 * M_PI) - M_PI;

    // Apply range min/max thresholds, if the user supplied them
    if (laser_max_range_ > 0.0)
      ldata.range_max = std::min(laser_scan.range_max, (float)laser_max_range_);
    else
      ldata.range_max = laser_scan.range_max;
    double range_min;
    if (laser_min_range_ > 0.0)
      range_min = std::max(laser_scan.range_min, (float)laser_min_range_);
    else
      range_min = laser_scan.range_min;

    if (ldata.range_max <= 0.0 || range_min < 0.0) {
      HYPHA_LOG_ERROR("range_max or range_min from laser is negative! ignore this message.");
      return ScanResult::Done;  // ignore this.
    }

    // The AMCLLaserData destructor will free this memory
    ldata.ranges = new double[ldata.range_count][2];
    for (int i = 0; i < ldata.range_count; i++) {
      // amcl doesn't (yet) have a concept of min range.  So we'll map short
      // readings to max range.
      if (laser_scan.ranges[i] <= range_min)
        ldata.ranges[i][0] = ldata.range_max;
      else if (laser_scan.ranges[i] > ldata.range_max)
        ldata.ranges[i][0] = std::numeric_limits<decltype(ldata.range_max)>::max();
      else
        ldata.ranges[i][0] = laser_scan.ranges[i];
      // Compute bearing
      ldata.ranges[i][1] = angle_min + (i * angle_increment);
    }

    lasers_[laser_index]->UpdateSensor(pf_, (AMCLSensorData*)&ldata);

    lasers_update_[laser_index] = false;

    pf_odom_pose_ = pose;

    // Resample the particles
    if (!(++resample_count_ % resample_interval_)) {
      pf_update_resample(pf_);
      resampled = true;
    }

    pf_sample_set_t* set = pf_->sets + pf_->current_set;

    // Publish the resulting cloud
    if (!m_force_update) {
      geometry_msgs::PoseArray cloud_msg;
      cloud_msg.header.stamp = time.stamp;
      cloud_msg.header.frame_id = global_frame_id_;
      cloud_msg.poses.resize(set->sample_count);
      for (int i = 0; i < set->sample_count; i++) {
        cloud_msg.poses[i].position.x = set->samples[i].pose.v[0];
        cloud_msg.poses[i].position.y = set->samples[i].pose.v[1];
        cloud_msg.poses[i].position.z = 0;
        const Transform q = Transform::fromPlanar(0.0, 0.0, set->samples[i].pose.v[2]);
        cloud_msg.poses[i].orientation.x = q.rotation().x;
        cloud_msg.poses[i].orientation.y = q.rotation().y;
        cloud_msg.poses[i].orientation.z = q.rotation().z;
        cloud_msg.poses[i].orientation.w = q.rotation().w;
      }
      particlecloud.send(cloud_msg);
    }
  }

  if (resampled || force_publication) {
    // Read out the current hypotheses
    double max_weight = 0.0;
    int max_weight_hyp = -1;
    std::vector<amcl_hyp_t> hyps;
    hyps.resize(pf_->sets[pf_->current_set].cluster_count);
    for (int hyp_count = 0; hyp_count < pf_->sets[pf_->current_set].cluster_count; hyp_count++) {
      double weight;
      pf_vector_t pose_mean;
      pf_matrix_t pose_cov;
      if (!pf_get_cluster_stats(pf_, hyp_count, &weight, &pose_mean, &pose_cov)) {
        HYPHA_LOG_ERROR("Couldn't get stats on cluster {}", hyp_count);
        break;
      }

      hyps[hyp_count].weight = weight;
      hyps[hyp_count].pf_pose_mean = pose_mean;
      hyps[hyp_count].pf_pose_cov = pose_cov;

      if (hyps[hyp_count].weight > max_weight) {
        max_weight = hyps[hyp_count].weight;
        max_weight_hyp = hyp_count;
      }
    }

    if (max_weight > 0.0) {
      geometry_msgs::PoseWithCovarianceStamped p;
      // Fill in the header
      p.header.frame_id = global_frame_id_;
      p.header.stamp = laser_scan.header.stamp;
      // Copy in the pose
      p.pose.pose.position.x = hyps[max_weight_hyp].pf_pose_mean.v[0];
      p.pose.pose.position.y = hyps[max_weight_hyp].pf_pose_mean.v[1];

      const Transform q = Transform::fromPlanar(0.0, 0.0, hyps[max_weight_hyp].pf_pose_mean.v[2]);
      p.pose.pose.orientation.x = q.rotation().x;
      p.pose.pose.orientation.y = q.rotation().y;
      p.pose.pose.orientation.z = q.rotation().z;
      p.pose.pose.orientation.w = q.rotation().w;
      // Copy in the covariance, converting from 3-D to 6-D
      pf_sample_set_t* set = pf_->sets + pf_->current_set;
      for (int i = 0; i < 2; i++) {
        for (int j = 0; j < 2; j++) {
          // Report the overall filter covariance, rather than the
          // covariance for the highest-weight cluster
          p.pose.covariance[6 * i + j] = set->cov.m[i][j];
        }
      }
      // Report the overall filter covariance, rather than the
      // covariance for the highest-weight cluster
      p.pose.covariance[6 * 5 + 5] = set->cov.m[2][2];

      amcl_pose.send(p);
      last_published_pose = p;

      // subtracting base to odom from map to base and send map to odom instead
      const Transform map_to_base = Transform::fromPlanar(
        hyps[max_weight_hyp].pf_pose_mean.v[0], hyps[max_weight_hyp].pf_pose_mean.v[1],
        hyps[max_weight_hyp].pf_pose_mean.v[2]);
      latest_tf_ = *odom_pose * map_to_base.inverse();  // odom to map
      latest_tf_valid_ = true;

      sendMapToOdom(laser_scan.header.stamp);
    } else {
      HYPHA_LOG_ERROR("No pose!");
    }
  } else if (latest_tf_valid_) {
    // Nothing changed, so we'll just republish the last transform, to keep
    // everybody happy.
    sendMapToOdom(laser_scan.header.stamp);
  }

  return ScanResult::Done;
}

void
AmclNode::sendMapToOdom(const hypha_msgs::RosTime& scan_stamp)
{
  if (!tf_broadcast_) {
    return;
  }
  // We want to send a transform that is good up until a
  // tolerance time so that odom can be used
  const std::optional<hypha::Time> stamp = hypha::fromRosTime(scan_stamp);
  geometry_msgs::TransformStamped tmp_tf_stamped;
  tmp_tf_stamped.header.frame_id = global_frame_id_;
  tmp_tf_stamped.header.stamp = hypha::toRosTime(*stamp + transform_tolerance_);
  tmp_tf_stamped.child_frame_id = odom_frame_id_;
  tmp_tf_stamped.transform = latest_tf_.inverse().toMsg();
  tf2_msgs::TFMessage message;
  message.transforms.push_back(tmp_tf_stamped);
  tf.send(message);
  sent_first_transform_ = true;
}

void
AmclNode::initialPoseReceived(const geometry_msgs::PoseWithCovarianceStamped& msg, const hypha::CycleTime& time)
{
  handleInitialPoseMessage(msg, time);
  if (force_update_after_initialpose_) {
    m_force_update = true;
  }
}

void
AmclNode::handleInitialPoseMessage(const geometry_msgs::PoseWithCovarianceStamped& msg, const hypha::CycleTime& time)
{
  if (msg.header.frame_id == "") {
    // This should be removed at some point
    HYPHA_LOG_WARN("Received initial pose with empty frame_id.  You should always supply a frame_id.");
  }
  // We only accept initial pose estimates in the global frame, #5148.
  else if (stripSlash(msg.header.frame_id) != global_frame_id_) {
    HYPHA_LOG_WARN(
      "Ignoring initial pose in frame \"{}\"; initial poses must be in the global frame, \"{}\"",
      stripSlash(msg.header.frame_id), global_frame_id_);
    return;
  }

  // In case the client sent us a pose estimate in the past, integrate the
  // intervening odometric change: how the base moved in the odom frame from the stamp of the
  // estimate to now (a stamp of 0 is now).
  Transform tx_odom;
  const std::optional<hypha::Time> stamp = hypha::fromRosTime(msg.header.stamp);
  if (stamp.has_value() && stamp->nanos() != 0) {
    const auto then = getOdomTransform(*stamp);
    const auto now = transforms.lookupLatest(odom_frame_id_, base_frame_id_);
    if (then.has_value() && now.has_value()) {
      tx_odom = then->inverse() * Transform::fromMsg(now->transform);
    } else if (sent_first_transform_) {
      // If we've never sent a transform, then this is normal, because the
      // global_frame_id_ frame doesn't exist.  We only care about in-time
      // transformation for on-the-move pose-setting, so ignoring this
      // startup condition doesn't really cost us anything.
      HYPHA_LOG_WARN("Failed to transform initial pose in time");
    }
  }

  const Transform pose_new = Transform::fromMsg(msg.pose.pose) * tx_odom;

  // Transform into the global frame

  HYPHA_LOG_INFO(
    "Setting pose ({:.6f}): {:.3f} {:.3f} {:.3f}", time.now.nanos() * 1e-9, pose_new.origin().x, pose_new.origin().y,
    pose_new.yaw());
  // Re-initialize the filter
  pf_vector_t pf_init_pose_mean = pf_vector_zero();
  pf_init_pose_mean.v[0] = pose_new.origin().x;
  pf_init_pose_mean.v[1] = pose_new.origin().y;
  pf_init_pose_mean.v[2] = pose_new.yaw();
  pf_matrix_t pf_init_pose_cov = pf_matrix_zero();
  // Copy in the covariance, converting from 6-D to 3-D
  for (int i = 0; i < 2; i++) {
    for (int j = 0; j < 2; j++) {
      pf_init_pose_cov.m[i][j] = msg.pose.covariance[6 * i + j];
    }
  }
  pf_init_pose_cov.m[2][2] = msg.pose.covariance[6 * 5 + 5];

  initial_pose_hyp_ = std::make_unique<amcl_hyp_t>();
  initial_pose_hyp_->pf_pose_mean = pf_init_pose_mean;
  initial_pose_hyp_->pf_pose_cov = pf_init_pose_cov;
  applyInitialPose();
}

/**
 * If initial_pose_hyp_ and map_ are both non-null, apply the initial
 * pose to the particle filter state.  initial_pose_hyp_ is deleted
 * and set to NULL after it is used.
 */
void
AmclNode::applyInitialPose()
{
  if (initial_pose_hyp_ != nullptr && map_ != nullptr) {
    pf_init(pf_, initial_pose_hyp_->pf_pose_mean, initial_pose_hyp_->pf_pose_cov);
    pf_init_ = false;

    initial_pose_hyp_.reset();
  }
}

void
AmclNode::standardDeviationDiagnostics(hypha::DiagnosticStatusWrapper& diagnostic_status)
{
  double std_x = sqrt(last_published_pose.pose.covariance[6 * 0 + 0]);
  double std_y = sqrt(last_published_pose.pose.covariance[6 * 1 + 1]);
  double std_yaw = sqrt(last_published_pose.pose.covariance[6 * 5 + 5]);

  diagnostic_status.add("std_x", std_x);
  diagnostic_status.add("std_y", std_y);
  diagnostic_status.add("std_yaw", std_yaw);
  diagnostic_status.add("std_warn_level_x", std_warn_level_x_);
  diagnostic_status.add("std_warn_level_y", std_warn_level_y_);
  diagnostic_status.add("std_warn_level_yaw", std_warn_level_yaw_);

  if (std_x > std_warn_level_x_ || std_y > std_warn_level_y_ || std_yaw > std_warn_level_yaw_) {
    diagnostic_status.summary(diagnostic_msgs::DiagnosticStatus::WARN, "Too large");
  } else {
    diagnostic_status.summary(diagnostic_msgs::DiagnosticStatus::OK, "OK");
  }
}

void
AmclNode::processPending(const hypha::CycleTime& time)
{
  uint32_t processed = 0;
  while (!pending_.empty() && processed < kMaxScansPerStep) {
    if (laserReceived(pending_.front(), time) == ScanResult::WaitForTf) {
      break;
    }
    pending_.pop_front();
    ++processed;
  }
}

void
AmclNode::scheduleStep(const hypha::CycleTime& time)
{
  if (!pending_.empty()) {
    setDeadline(time.now + kTransformRetry);
  } else if (map_call_) {
    setDeadline(map_call_deadline_);
  } else if (map_ == nullptr && !use_map_topic_) {
    setDeadline(map_retry_at_);
  } else {
    clearDeadline();
  }
}

hypha::State
AmclNode::step(const hypha::CycleTime& time)
{
  // the services: each request is answered in the step that reads it
  for (auto& request : global_localization.requests()) {
    globalLocalizationCallback();
    request.reply(std_srvs::Empty::Response{});
  }
  for (auto& request : request_nomotion_update.requests()) {
    // force nomotion updates (amcl updating without requiring motion)
    m_force_update = true;
    request.reply(std_srvs::Empty::Response{});
  }
  for (auto& request : set_map.requests()) {
    nav_msgs::SetMap::Response response;
    setMapCallback(*request, response);
    handleInitialPoseMessage((*request).initial_pose, time);
    if (force_update_after_set_map_) {
      m_force_update = true;
    }
    request.reply(response);
  }

  // the map: from the service static_map, or from the topic
  if (use_map_topic_) {
    if (!map_topic.enabled()) {
      HYPHA_LOG_ERROR_THROTTLE(10.0, "use_map_topic is set, and [ports.inputs.map] names no topic");
    }
    for (const nav_msgs::OccupancyGrid& msg : map_topic.samples()) {
      if (first_map_only_ && first_map_received_) {
        continue;
      }
      handleMapMessage(msg);
      first_map_received_ = true;
    }
  } else {
    requestMap(time);
  }

  if (initialpose.enabled()) {
    for (const geometry_msgs::PoseWithCovarianceStamped& msg : initialpose.samples()) {
      initialPoseReceived(msg, time);
    }
  }

  // the scans, and the ones that waited for their transform
  for (const sensor_msgs::LaserScan& laser_scan : scan.samples()) {
    if (pending_.size() >= 100) {
      HYPHA_LOG_WARN_THROTTLE(5.0, "Scans wait for the transform of odom to base: the oldest is dropped");
      pending_.pop_front();
    }
    pending_.push_back(laser_scan);
  }
  processPending(time);
  scheduleStep(time);

  // 15 s without a laser scan is a warning
  if (check_laser_timer_.poll(time)) {
    checkLaserReceived(time);
  }

  diagnostic_updater_.update(time.now);
  // a localization with no scans is not working
  return map_ == nullptr ? hypha::waiting("no map yet") : hypha::companions::stateOf(scan, "laser scan");
}

}  // namespace amcl
