#include "ur5e_demo/ur5e_sim.h"

#include <hypha_log/hypha_log.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <iterator>

HYPHA_LOG_MODULE_INIT("ur5e_sim")

namespace ur5e_demo {

namespace {

namespace constraints = hypha::constraints;

/// The URDF of the arm for a viewer, its `{assets}` replaced by the file:// URL of the meshes
/// of the model: next to ur5e.xml, in the directory `assets` the model names as meshdir.
std::string readDescription()
{
  const std::filesystem::path model = std::filesystem::absolute(hypha::config().path("model_file"));
  const std::string           urdf_file = hypha::config().path("urdf_file");
  std::ifstream               file(urdf_file);
  if (!file) {
    throw hypha::ConfigError("ur5e_sim: cannot read urdf_file '" + urdf_file + "'");
  }
  std::string       text{std::istreambuf_iterator<char>(file), std::istreambuf_iterator<char>()};
  const std::string token = "{assets}";
  const std::string assets = "file://" + (model.parent_path() / "assets").string();
  for (size_t at = text.find(token); at != std::string::npos; at = text.find(token, at)) {
    text.replace(at, token.size(), assets);
    at += assets.size();
  }
  return text;
}

std_msgs::String descriptionMessage(const std::string& text)
{
  std_msgs::String message;
  message.data = text;
  return message;
}

}  // namespace

Ur5eSim::Ur5eSim()
  : description_(readDescription()),
    robot_description(
      *this, "robot_description", hypha::latched,
      hypha::maxPayloadDynamic(hypha::serializedSize(descriptionMessage(description_)))),
    frame_id_(hypha::config().required<std::string>("frame_id", constraints::nonempty()))
{
  const std::string model_file = hypha::config().path("model_file");
  char              error[1000] = "";
  // what the servos hold up against is the arm's own weight: a UR holds its pose, so the bodies
  // are carried by gravity compensation, and the servos only follow the command. MuJoCo
  // compensates only what the compiled model says it does, so it is set on the spec, before
  // the compile, not on the model.
  mjSpec* spec = mj_parseXML(model_file.c_str(), nullptr, error, sizeof error);
  if (spec == nullptr) {
    throw hypha::ConfigError("ur5e_sim: cannot load '" + model_file + "': " + error);
  }
  if (hypha::config().required<bool>("gravity_compensation")) {
    for (mjsElement* element = mjs_firstElement(spec, mjOBJ_BODY); element != nullptr;
         element = mjs_nextElement(spec, element)) {
      mjs_asBody(element)->gravcomp = 1.0;
    }
  }
  model_ = mj_compile(spec, nullptr);
  if (model_ == nullptr) {
    const std::string reason = mjs_getError(spec);
    mj_deleteSpec(spec);
    throw hypha::ConfigError("ur5e_sim: cannot compile '" + model_file + "': " + reason);
  }
  mj_deleteSpec(spec);
  data_ = mj_makeData(model_);

  // the arm: hinge joints, each with a position servo
  for (int joint = 0; joint < model_->njnt; ++joint) {
    if (model_->jnt_type[joint] != mjJNT_HINGE) {
      throw hypha::ConfigError("ur5e_sim: the model has a joint that is no hinge");
    }
    int servo = -1;
    for (int actuator = 0; actuator < model_->nu; ++actuator) {
      if (model_->actuator_trntype[actuator] == mjTRN_JOINT && model_->actuator_trnid[2 * actuator] == joint) {
        servo = actuator;
      }
    }
    if (servo < 0) {
      throw hypha::ConfigError("ur5e_sim: a joint of the model has no actuator");
    }
    names_.emplace_back(mj_id2name(model_, mjOBJ_JOINT, joint));
    qpos_.push_back(model_->jnt_qposadr[joint]);
    dof_.push_back(model_->jnt_dofadr[joint]);
    actuator_.push_back(servo);
  }
  if (names_.size() != 6) {
    throw hypha::ConfigError("ur5e_sim: the model has " + std::to_string(names_.size()) + " joints, not six");
  }
  const std::string site = hypha::config().required<std::string>("tcp_site", constraints::nonempty());
  site_ = mj_name2id(model_, mjOBJ_SITE, site.c_str());
  if (site_ < 0) {
    throw hypha::ConfigError("ur5e_sim: the model has no site '" + site + "'");
  }

  // the arm starts at rest where the file says, its servos holding it
  const std::array<double, 6> initial = hypha::config().required<std::array<double, 6>>("initial_positions");
  for (size_t i = 0; i < names_.size(); ++i) {
    data_->qpos[qpos_[i]] = initial[i];
    data_->ctrl[actuator_[i]] = initial[i];
  }
  mj_forward(model_, data_);

  // the step is the clock step; MuJoCo takes it in `substeps` of its own
  const hypha::ConfigView clock = hypha::config("clock");
  const int64_t           period_ms = clock.required<int64_t>("period_ms", constraints::range(1, 1000));
  substeps_ = static_cast<int>(hypha::config().required<int64_t>("substeps", constraints::range(1, 100)));
  model_->opt.timestep = static_cast<double>(period_ms) / 1000.0 / substeps_;
  this->setRate(hypha::Hz(1000.0 / static_cast<double>(period_ms)));
  hypha::ClockDriverOptions driver;
  driver.start = hypha::Time::fromSeconds(clock.required<double>("start_s"));
  driver.timeout = hypha::Duration::fromSeconds(clock.required<double>("timeout_s", constraints::positive()));
  // Unset: as fast as the participants allow; 1.0 paces the run to the wall clock.
  driver.realTimeFactor = clock.optional<double>("real_time_factor", constraints::positive());
  for (const hypha::ConfigView entry : clock.list("participants")) {
    driver.participants.push_back(entry.required<std::string>("", constraints::nonempty()));
  }
  if (driver.participants.empty()) {
    throw hypha::ConfigError("ur5e_sim: [clock] participants names no node: a clock driver steps before any node joins");
  }
  this->setClockDriver(driver);
}

Ur5eSim::~Ur5eSim()
{
  if (data_ != nullptr) {
    mj_deleteData(data_);
  }
  if (model_ != nullptr) {
    mj_deleteModel(model_);
  }
}

hypha::State Ur5eSim::step(const hypha::CycleTime& time)
{
  // the targets: the servos follow the last ones they had
  if (joint_command.usable()) {
    const sensor_msgs::JointState& command = *joint_command;
    for (size_t i = 0; i < names_.size(); ++i) {
      const auto at = std::find(command.name.begin(), command.name.end(), names_[i]);
      const size_t index = static_cast<size_t>(at - command.name.begin());
      if (at != command.name.end() && index < command.position.size() && std::isfinite(command.position[index])) {
        data_->ctrl[actuator_[i]] = command.position[index];
      }
    }
  }
  for (int i = 0; i < substeps_; ++i) {
    mj_step(model_, data_);
  }

  sensor_msgs::JointState state;
  state.header.stamp = time.stamp;
  state.name = names_;
  for (size_t i = 0; i < names_.size(); ++i) {
    state.position.push_back(data_->qpos[qpos_[i]]);
    state.velocity.push_back(data_->qvel[dof_[i]]);
    state.effort.push_back(data_->qfrc_actuator[dof_[i]]);
  }
  joint_states.send(state);

  if (tcp_pose.enabled()) {
    geometry_msgs::PoseStamped pose;
    pose.header.stamp = time.stamp;
    pose.header.frame_id = frame_id_;
    const mjtNum* position = data_->site_xpos + 3 * site_;
    pose.pose.position.x = position[0];
    pose.pose.position.y = position[1];
    pose.pose.position.z = position[2];
    mjtNum q[4];
    mju_mat2Quat(q, data_->site_xmat + 9 * site_);  // w, x, y, z
    pose.pose.orientation.w = q[0];
    pose.pose.orientation.x = q[1];
    pose.pose.orientation.y = q[2];
    pose.pose.orientation.z = q[3];
    tcp_pose.send(pose);
  }
  if (!description_sent_) {
    description_sent_ = true;
    robot_description.send(descriptionMessage(description_));
  }
  return hypha::ready();
}

}  // namespace ur5e_demo
