#include "play_catch/plant.h"

#include <algorithm>
#include <cmath>
#include <numbers>
#include <sstream>
#include <stdexcept>
#include <vector>

namespace play_catch {

namespace {

constexpr double kSpread = 0.113;  // how fast a round jet widens: from its middle to 1/e
constexpr double kThread = 0.004;  // m, half the thickness of the net

struct Grid
{
  std::vector<Vec3>              points;
  std::vector<std::array<int, 3>> triangles;
  std::array<int, kAircraft>     corners;
};

/// The net, level, its middle at the origin.
Grid makeGrid(const Setup::Net& net)
{
  const int                     n = net.edges;
  std::array<Vec3, kAircraft>   c;
  for (int i = 0; i < kAircraft; ++i) {
    c[i] = net.corner() * Setup::cornerDirection(i);
  }
  const auto index = [n](int i, int j) { return i * (n + 1) - i * (i - 1) / 2 + j; };
  Grid       grid;
  for (int i = 0; i <= n; ++i) {
    for (int j = 0; j <= n - i; ++j) {
      // sewn with a pocket: the hem is straight, and the cloth within it is cut larger than a flat triangle
      const double a = double(i) / n, b = double(j) / n;
      grid.points.push_back(c[0] + (c[1] - c[0]) * a + (c[2] - c[0]) * b - Vec3(0, 0, net.pocket * 27 * a * b * (1 - a - b)));
      if (i + j < n) {
        grid.triangles.push_back({index(i, j), index(i + 1, j), index(i, j + 1)});
      }
      if (i + j < n - 1) {
        grid.triangles.push_back({index(i + 1, j), index(i + 1, j + 1), index(i, j + 1)});
      }
    }
  }
  grid.corners = {index(0, 0), index(n, 0), index(0, n)};
  return grid;
}

/// Contacts: the ball meets net, ground and aircraft; the net ground and aircraft; the aircraft each other.
std::string describe(const Setup& setup, const Grid& grid, double ball_mass)
{
  std::ostringstream xml;
  xml << R"(<mujoco><compiler angle="radian"/><option timestep=")" << Plant::kStep << R"(" gravity="0 0 )" << -setup.aircraft.gravity
      << R"(" integrator="implicitfast" solver="CG" iterations="30" tolerance="1e-6"/><size memory="50M"/><worldbody>
<geom name="ground" type="plane" size="0 0 1" contype="1" conaffinity="1"/>
<body name="ball"><freejoint/><geom name="ball" type="sphere" size=")" << setup.ball.radius << R"(" mass=")" << ball_mass
      << R"(" solref="0.01 0.7" friction="0.6 0.005 0.002" condim="6" contype="1" conaffinity="1"/></body>)";
  for (int i = 0; i < kAircraft; ++i) {
    const auto& v = setup.aircraft;
    xml << "<body name=\"aircraft" << i << "\"><freejoint/><inertial pos=\"0 0 0\" mass=\"" << v.uav_mass << "\" diaginertia=\""
        << v.uav_inertia.transpose() << "\"/><geom name=\"aircraft" << i << "\" type=\"sphere\" size=\"" << setup.aircraft_radius
        << "\" contype=\"1\" conaffinity=\"1\"/><site name=\"hook" << i << "\" pos=\"" << setup.hookOf(i).transpose() << "\"/></body>";
  }
  xml << "<flexcomp name=\"net\" type=\"direct\" dim=\"2\" radius=\"" << kThread << "\" mass=\"" << setup.net.mass << "\" point=\"";
  for (const Vec3& p : grid.points) {
    xml << p.transpose() << ' ';
  }
  xml << "\" element=\"";
  for (const auto& t : grid.triangles) {
    xml << t[0] << ' ' << t[1] << ' ' << t[2] << ' ';
  }
  xml << R"("><edge equality="true" solref="0.006 1"/><contact selfcollide="none" solref="0.01 1" contype="1" conaffinity="1"/></flexcomp>
</worldbody></mujoco>)";
  return xml.str();
}

}  // namespace

Plant::Plant(const Setup& setup, const Effects& effects)
  : setup_(setup), effects_(effects), random_(effects.seed), ball_mass_(setup.ball.mass), ball_drag_(setup.ball.drag_area)
{
  thrust_factor_.fill(1.0);
  specific_force_.fill(Vec3::Zero());
  if (effects.mismatch) {
    const auto off = [&](double most) { return 1.0 + random_.uniform(-most, most); };
    ball_mass_ *= off(effects.ball_mass_off);
    ball_drag_ *= off(effects.ball_drag_off);
    std::ranges::for_each(thrust_factor_, [&](double& factor) { factor = off(effects.thrust_off); });
  }

  if (effects.wind) {
    const double speed = random_.uniform(0, setup.wind), from = random_.uniform(0, 2 * std::numbers::pi);
    wind_ = speed * Vec3(std::cos(from), std::sin(from), 0);
  }

  const Grid grid = makeGrid(setup.net);
  char       error[1000] = "";
  const std::unique_ptr<mjSpec, decltype(&mj_deleteSpec)> spec(
    mj_parseXMLString(describe(setup, grid, ball_mass_).c_str(), nullptr, error, sizeof error), mj_deleteSpec);
  if (!spec) {
    throw std::runtime_error(std::string("the world does not parse: ") + error);
  }
  for (int i = 0; i < kAircraft; ++i) {
    const std::string number = std::to_string(i), corner = "corner" + number, hook = "hook" + number;
    mjsBody*          body = mjs_findBody(spec.get(), ("net_" + std::to_string(grid.corners[i])).c_str());
    if (body == nullptr) {
      throw std::runtime_error("the net has no corner " + number);
    }
    mjs_setName(mjs_addSite(body, nullptr)->element, corner.c_str());
    mjsTendon* string = mjs_addTendon(spec.get(), nullptr);
    string->limited = mjLIMITED_TRUE;
    string->range[0] = 0;
    string->range[1] = setup.net.string;
    string->solref_limit[0] = 0.006;
    string->solref_limit[1] = 1;
    mjs_wrapSite(string, hook.c_str());
    mjs_wrapSite(string, corner.c_str());
  }
  model_.reset(mj_compile(spec.get(), nullptr));
  if (!model_) {
    throw std::runtime_error(std::string("the world does not compile: ") + mjs_getError(spec.get()));
  }
  data_.reset(mj_makeData(model_.get()));

  for (int i = 0; i < kAircraft; ++i) {
    aircraft_[i] = this->body("aircraft" + std::to_string(i));
    corners_[i] = this->body("net_" + std::to_string(grid.corners[i])).id;
  }
  ball_ = this->body("ball");
  for (size_t p = 0; p < grid.points.size(); ++p) {
    points_.push_back(this->body("net_" + std::to_string(p)).id);
  }
  ball_geom_ = mj_name2id(model_.get(), mjOBJ_GEOM, "ball");
  ground_geom_ = mj_name2id(model_.get(), mjOBJ_GEOM, "ground");
}

Plant::Body Plant::body(const std::string& name) const
{
  const int id = mj_name2id(model_.get(), mjOBJ_BODY, name.c_str());
  if (id < 0) {
    throw std::runtime_error("the world has no body '" + name + "'");
  }
  return {id, model_->jnt_qposadr[model_->body_jntadr[id]], model_->body_dofadr[id]};
}

void Plant::reset(const Vec3& ball)
{
  mj_resetData(model_.get(), data_.get());
  steps_ = 0;
  held_.reset();
  touch_ = {};
  const auto place = [&](const Body& b, const Vec3& position) {
    double* q = data_->qpos + b.qpos;
    std::copy_n(position.data(), 3, q);
    q[3] = 1;
    q[4] = q[5] = q[6] = 0;
  };
  place(ball_, ball);
  for (int i = 0; i < kAircraft; ++i) {
    place(aircraft_[i], setup_.wait + (setup_.net.corner() + setup_.net.string) * Setup::cornerDirection(i) - setup_.hookOf(i));
    speeds_[i].fill(setup_.aircraft.speedOf(setup_.aircraft.uav_mass * setup_.aircraft.gravity / 4 / thrust_factor_[i]));
    specific_force_[i] = Vec3(0, 0, setup_.aircraft.gravity);
  }
  for (const int id : points_) {  // slides along the axes of the world, zero in the plane of the origin
    for (int k = 0; k < 3; ++k) {
      data_->qpos[model_->jnt_qposadr[model_->body_jntadr[id] + k]] = setup_.wait[k];
    }
  }
  ball_force_ = Vec3(0, 0, setup_.aircraft.gravity);
  mj_forward(model_.get(), data_.get());
  this->blow();
}

void Plant::blow()
{
  for (int i = 0; i < kAircraft; ++i) {
    const UavState state = this->aircraft(i);
    double         thrust = 0;
    for (const double speed : speeds_[i]) {
      thrust += thrust_factor_[i] * setup_.aircraft.thrustOf(speed);
    }
    // the momentum of a jet stays: density pi/2 width^2 speed^2 is the thrust, however wide it has become
    wash_[i] = {state.position, state.attitude * -Vec3::UnitZ(), std::sqrt(2 * thrust / (setup_.aircraft.air_density * std::numbers::pi))};
  }
}

Vec3 Plant::air(const Vec3& place, int but) const
{
  Vec3 air = wind_;
  for (int i = 0; i < kAircraft; ++i) {
    const Vec3   off = place - wash_[i].from;
    const double along = off.dot(wash_[i].along);
    if (i == but || along <= 0) {
      continue;
    }
    const double width = setup_.wake + kSpread * along, aside = (off.squaredNorm() - along * along) / (width * width);
    if (aside < 9.0) {
      air += wash_[i].strength / width * std::exp(-aside) * wash_[i].along;
    }
  }
  return air;
}

void Plant::hold(const Flight& ball, const Vec3& acceleration)
{
  held_ = Held{ball, acceleration};
}

void Plant::step(const std::array<Rotors, kAircraft>& thrusts)
{
  const auto& vehicle = setup_.aircraft;
  mju_zero(data_->xfrc_applied, 6 * model_->nbody);
  const auto apply = [&](int id, const Vec3& force, const Vec3& torque) {  // world, at the centre of mass
    for (int k = 0; k < 3; ++k) {
      data_->xfrc_applied[6 * id + k] = force[k];
      data_->xfrc_applied[6 * id + 3 + k] = torque[k];
    }
  };
  this->blow();
  for (int i = 0; i < kAircraft; ++i) {
    const UavState state = this->aircraft(i);
    Rotors         given;
    for (size_t r = 0; r < 4; ++r) {
      const double wanted = vehicle.speedOf(thrusts[i][r]);
      speeds_[i][r] = effects_.rotor_lag ? wanted + (speeds_[i][r] - wanted) * std::exp(-kStep / vehicle.rotor_lag) : wanted;
      given[r] = thrust_factor_[i] * vehicle.thrustOf(speeds_[i][r]);
    }
    const Eigen::Vector4d rotors = slung_load::wrench(vehicle, given);
    apply(aircraft_[i].id, state.attitude * Vec3(0, 0, rotors[0]) + vehicle.drag(vehicle.uav_area, state.velocity, this->air(state.position, i)),
          state.attitude * Vec3(rotors.tail<3>()));
  }
  if (held_) {
    double* q = data_->qpos + ball_.qpos;
    double* v = data_->qvel + ball_.dof;
    std::copy_n(held_->ball.position.data(), 3, q);
    std::copy_n(held_->ball.velocity.data(), 3, v);
    std::fill_n(v + 3, 3, 0.0);
    apply(ball_.id, ball_mass_ * (held_->acceleration + Vec3(0, 0, vehicle.gravity)), Vec3::Zero());
  } else {
    const Flight ball = this->ball();
    apply(ball_.id, vehicle.drag(ball_drag_, ball.velocity, this->air(ball.position)), Vec3::Zero());
  }
  const double thread = setup_.net.drag_area / static_cast<double>(points_.size());
  for (const int id : points_) {  // a point slides along the axes of the world
    const int  dof = model_->body_dofadr[id];
    const Vec3 velocity = Eigen::Map<const Vec3>(data_->qvel + dof);
    apply(id, vehicle.drag(thread, velocity, this->air(this->at(id))), Vec3::Zero());
  }
  mj_step(model_.get(), data_.get());
  ++steps_;

  const Vec3 up(0, 0, vehicle.gravity);
  for (int i = 0; i < kAircraft; ++i) {
    specific_force_[i] = this->aircraft(i).attitude.conjugate() * (Eigen::Map<const Vec3>(data_->qacc + aircraft_[i].dof) + up);
  }
  ball_force_ = Eigen::Map<const Vec3>(data_->qacc + ball_.dof) + up;
  this->look();
}

void Plant::look()
{
  touch_ = {};
  const auto isAircraft = [&](int geom) {
    return geom >= 0 && std::ranges::any_of(aircraft_, [&](const Body& b) { return model_->geom_bodyid[geom] == b.id; });
  };
  for (int c = 0; c < data_->ncon; ++c) {
    const mjContact& contact = data_->contact[c];
    const int        a = contact.geom[0], b = contact.geom[1];  // -1: the net
    touch_.aircraft |= isAircraft(a) || isAircraft(b);
    if (a == ball_geom_ || b == ball_geom_) {
      const int other = a == ball_geom_ ? b : a;
      touch_.ball_net |= other < 0;
      touch_.ball_ground |= other == ground_geom_;
    }
  }
  for (int i = 0; i < kAircraft; ++i) {  // a straight string that goes up through the rotors' plane where they are
    const UavState state = this->aircraft(i);
    const Vec3     hook = setup_.hookOf(i);
    const Vec3     along = state.attitude.conjugate() * (this->corner(i) - state.position) - hook;
    touch_.aircraft |= along.norm() > 0.98 * setup_.net.string && along.z() > -hook.z() &&
                       (hook.head<2>() - hook.z() / along.z() * along.head<2>()).norm() < setup_.aircraft_radius;
  }
}

double Plant::time() const
{
  return static_cast<double>(steps_) * kStep;
}

UavState Plant::aircraft(int i) const
{
  const double* q = data_->qpos + aircraft_[i].qpos;
  const double* v = data_->qvel + aircraft_[i].dof;
  return {Vec3(q[0], q[1], q[2]), Vec3(v[0], v[1], v[2]), Eigen::Quaterniond(q[3], q[4], q[5], q[6]), Vec3(v[3], v[4], v[5])};
}

Flight Plant::ball() const
{
  const double* q = data_->qpos + ball_.qpos;
  const double* v = data_->qvel + ball_.dof;
  return {Vec3(q[0], q[1], q[2]), Vec3(v[0], v[1], v[2])};
}

std::vector<Vec3> Plant::net() const
{
  std::vector<Vec3> points;
  for (const int id : points_) {
    points.push_back(this->at(id));
  }
  return points;
}

Vec3 Plant::corner(int i) const
{
  return this->at(corners_[i]);
}

}  // namespace play_catch
