#pragma once

/// @file
/// Joint: a Kalman filter over the same whole system that the gain is made for. It is fed by what the aircraft say (heard) and by the load's own
/// estimator, and knows what each of those cannot: that five bodies hang together by four cables whose lengths and stiffness stay what they are.
///
/// The estimates it is fed are filtered already, so that their errors last. They count as if each were a rare measurement (the deviations below are for one
/// sample every 2 ms), and what is new in them from one sample to the next is taken from the accelerometers instead.

#include "law.h"
#include "riccati_design.h"

namespace slung_load::lab::riccati {

class Joint
{
public:
  // the errors: load p v turn rate; each aircraft p v; then what is unknown
  static constexpr int kMoves = 12 + 24, kN = kMoves + 1 + 3 + 3 + 1 + 4 + 12 + 4 + 4 + 12 + 12 + 2;
  static constexpr int aMass = 36, aWind = 37, aForce = 40, aSoft = 43, aLonger = 44, aShove = 48, aFactor = 60, aCell = 64, aFelt = 68, aPlace = 80, aBlades = 92;
  static constexpr int uav(int i) { return 12 + 6 * i; }
  using Vector = Eigen::Matrix<double, kN, 1>;
  using Square = Eigen::Matrix<double, kN, kN>;

  struct Heard
  {
    double                               time;
    std::array<Aircraft, 4>              uavs;
    std::optional<State>                 load;  ///< of the load's estimator, when it is as new as the rest
    Outside                              outside;
  };

  explicit Joint(const Vehicle& vehicle) : model_(vehicle) {}

  bool                         started() const { return started_; }
  double                       time() const { return time_; }
  const World&                 world() const { return x_; }
  /// For the gain it is one, what pushes an aircraft and what makes it seem so.
  Unknown unknown() const
  {
    Unknown d = d_;
    for (int i = 0; i < 4; ++i) {
      d.shove[i] += felt_[i] + this->blades(x_.uav[i]);
    }
    return d;
  }
  const std::array<double, 4>& factors() const { return factor_; }
  const std::array<double, 4>& cells() const { return cell_; }
  /// N: the most that pushes a body and is in no model, a tilt that is taken wrongly not counted.
  double strange() const
  {
    double most = d_.force.norm();
    for (int i = 0; i < 4; ++i) {
      most = std::max(most, (felt_[i] + this->blades(x_.uav[i])).norm());
    }
    return most;
  }
  const Eigen::Vector2d&       blades() const { return blades_; }
  const Square&                covariance() const { return p_; }

  void take(const Heard& h)
  {
    if (!started_) {
      this->start(h);
      return;
    }
    const double dt = h.time - time_;
    if (dt < 5e-4) {
      return;
    }
    this->predict(std::min(dt, 0.02));
    time_ = h.time;
    this->correct(h, dt);
  }

  Pushing pushOf(int i, const Felt& felt) const
  {
    Rotors given;
    for (int r = 0; r < 4; ++r) {
      given[r] = factor_[i] * model_.vehicle().thrustOf(felt.rotor_speeds[r]);
    }
    const Eigen::Vector4d all = wrench(model_.vehicle(), given);
    return {all[0], all.tail<3>()};
  }

private:
  using Row = Eigen::Matrix<double, 1, kN>;

  static Eigen::Matrix3d cross(const Vec3& v)
  {
    Eigen::Matrix3d m;
    m << 0, -v.z(), v.y(), v.z(), 0, -v.x(), -v.y(), v.x(), 0;
    return m;
  }

  void start(const Heard& h)
  {
    if (!h.load) {
      return;
    }
    const State& s = *h.load;
    x_.load = {part(s, at::position), part(s, at::velocity), attitude(s).normalized(), part(s, at::body_rate)};
    factor_.fill(1.0), cell_.fill(0.0);
    d_ = {};
    d_.mass = h.outside.load_mass / model_.vehicle().load_mass - 1;
    d_.wind = h.outside.wind;
    for (int i = 0; i < 4; ++i) {
      const UavState& u = h.uavs[i].state;
      x_.uav[i] = {u.position, u.velocity, u.attitude, u.rate};
      x_.push[i] = this->pushOf(i, h.uavs[i].felt);
    }
    Vector size;
    size.segment<12>(0) << Vec3::Constant(0.02), Vec3::Constant(0.03), Vec3::Constant(0.02), Vec3::Constant(0.1);
    for (int i = 0; i < 4; ++i) {
      size.segment<6>(uav(i)) << Vec3::Constant(0.006), Vec3::Constant(0.01);
    }
    size[aMass] = 0.03;
    size.segment<3>(aWind) << 1.0, 1.0, 0.3;
    size.segment<3>(aForce).setConstant(0.2);
    size[aSoft] = knob("f_soft", 0.0004);
    size.segment<4>(aLonger).setConstant(knob("f_longer", 0.03));
    size.segment<12>(aShove).setConstant(0.4);
    size.segment<4>(aFactor).setConstant(0.05);
    size.segment<4>(aCell).setConstant(0.05);
    size.segment<12>(aFelt).setConstant(0.3);
    size.segment<12>(aPlace).setConstant(k_.place);
    size.segment<2>(aBlades) << k_.blades, k_.blades;
    blades_.setZero();
    felt_.fill(Vec3::Zero()), place_.fill(Vec3::Zero());
    p_ = size.cwiseAbs2().asDiagonal();
    last_load_ = x_.load.v;
    last_time_ = h.time;
    time_ = h.time;
    started_ = true;
  }

  /// Rotors that fly through the air lose thrust along their axis and are held back across it, both in proportion to the speed, N per m/s for an aircraft: in no
  /// data sheet, but the same for all four, and to be learnt while the cells are believed.
  Vec3 blades(const Body& b) const
  {
    const Vec3 against = b.v - d_.wind, up = b.q * Vec3::UnitZ(), along = against.dot(up) * up;
    return -blades_[0] * (against - along) - blades_[1] * along;
  }

  /// The accelerations of all five bodies at the estimate, the tensions, and their slopes.
  void look()
  {
    const Vehicle& vehicle = model_.vehicle();
    slope_.setZero();
    const Eigen::Matrix3d turn = x_.load.q.toRotationMatrix();
    const double          mass = vehicle.load_mass * (1 + d_.mass);
    const Vec3            inverse = vehicle.load_inertia.cwiseInverse(), down(0, 0, -vehicle.gravity);
    const auto            air = [&](double area, const Vec3& v) -> Eigen::Matrix3d {  // slope of the drag in the wind
      const Vec3   against = d_.wind - v;
      const double n = std::max(against.norm(), 1e-6);
      return 0.5 * vehicle.air_density * area * (n * Eigen::Matrix3d::Identity() + against * against.transpose() / n);
    };
    Vec3       force = vehicle.drag(vehicle.load_area, x_.load.v, d_.wind) + d_.force;
    Vec3       torque = -x_.load.w.cross(vehicle.load_inertia.cwiseProduct(x_.load.w));
    auto       load_v = slope_.middleRows<3>(3);
    auto       load_w = slope_.middleRows<3>(9);
    for (int i = 0; i < 4; ++i) {
      const Body& b = x_.uav[i];
      const Vec3& h = vehicle.load_hooks[i];
      const Vec3  hook = b.q * vehicle.uav_hook, swing = x_.load.w.cross(h);
      const Vec3  along = x_.load.p + turn * h - b.p - hook;
      const Vec3  speed = x_.load.v + turn * swing - b.v - (b.q * b.w).cross(hook);
      const double length = along.norm(), soft = 1 / kStiffness + d_.soft, stretch = length - vehicle.cable_length - d_.longer[i];
      const Vec3   s = along / length;
      const double raw = stretch / soft + vehicle.cable_damping * speed.dot(s);
      // whether a cable is taut its cell knows better: a model that wrongly thinks it slack would never hear otherwise
      const bool   taut = pulls_[i] ? *pulls_[i] > 0.5 : stretch > 0 && raw > 0;
      const double tension = taut ? raw : 0.0;
      tension_[i] = tension;
      const Vec3 on = tension * s;
      // slopes of the pull
      if (taut) {
        const Eigen::Matrix3d across = (Eigen::Matrix3d::Identity() - s * s.transpose()) / length;
        const Eigen::RowVector3d by_place = s.transpose() / soft + vehicle.cable_damping * speed.transpose() * across, by_speed = vehicle.cable_damping * s.transpose();
        Row& t = tight_[i];
        t.setZero();
        const Eigen::Matrix3d place_turn = -turn * cross(h), speed_turn = -turn * cross(swing);
        t.segment<3>(0) = by_place, t.segment<3>(3) = by_speed;
        t.segment<3>(6) = by_place * place_turn + by_speed * speed_turn;
        t.segment<3>(9) = by_speed * place_turn;
        t.segment<3>(uav(i)) = -by_place, t.segment<3>(uav(i) + 3) = -by_speed;
        t[aSoft] = -stretch / (soft * soft), t[aLonger + i] = -1 / soft;
        Eigen::Matrix<double, 3, kN> f = s * t;
        f.middleCols<3>(0) += tension * across, f.middleCols<3>(6) += tension * across * place_turn, f.middleCols<3>(uav(i)) -= tension * across;
        load_v -= f / mass;
        const Eigen::Matrix3d lever = inverse.asDiagonal() * cross(h);
        load_w -= lever * turn.transpose() * f;
        load_w.middleCols<3>(6) -= lever * cross(turn.transpose() * on);
        slope_.middleRows<3>(uav(i) + 3) = f / vehicle.uav_mass;
      } else {
        tight_[i].setZero();
      }
      force -= on;
      torque -= h.cross(turn.transpose() * on);
      const Vec3 up = b.q * Vec3::UnitZ();
      rate_.uav[i].v = down + (this->blades(b) + x_.push[i].thrust * up + on + vehicle.drag(vehicle.uav_area, b.v, d_.wind) + d_.shove[i] + felt_[i]) / vehicle.uav_mass;
      auto                  row = slope_.middleRows<3>(uav(i) + 3);
      const Eigen::Matrix3d by_air = air(vehicle.uav_area, b.v) / vehicle.uav_mass;
      row.middleCols<3>(uav(i) + 3) -= by_air, row.middleCols<3>(aWind) += by_air;
      row.middleCols<3>(aShove + 3 * i).diagonal().array() += 1 / vehicle.uav_mass;
      row.middleCols<3>(aFelt + 3 * i).diagonal().array() += 1 / vehicle.uav_mass;
      const Vec3            against = b.v - d_.wind, along_up = against.dot(up) * up;
      const Eigen::Matrix3d by_blades = (blades_[0] * Eigen::Matrix3d::Identity() + (blades_[1] - blades_[0]) * up * up.transpose()) / vehicle.uav_mass;
      row.middleCols<3>(uav(i) + 3) -= by_blades, row.middleCols<3>(aWind) += by_blades;
      row.col(aBlades) -= (against - along_up) / vehicle.uav_mass, row.col(aBlades + 1) -= along_up / vehicle.uav_mass;
      row.col(aFactor + i) += x_.push[i].thrust / factor_[i] / vehicle.uav_mass * up;
    }
    const Eigen::Matrix3d by_air = air(vehicle.load_area, x_.load.v) / mass;
    load_v.middleCols<3>(3) -= by_air, load_v.middleCols<3>(aWind) += by_air;
    load_v.middleCols<3>(aForce).diagonal().array() += 1 / mass;
    load_v.col(aMass) -= force / (mass * (1 + d_.mass));
    rate_.load.v = down + force / mass;
    rate_.load.w = torque.cwiseProduct(inverse);
    slope_.middleRows<3>(6).middleCols<3>(6) = -cross(x_.load.w);
    slope_.middleRows<3>(6).middleCols<3>(9).setIdentity();
  }

  void predict(double dt)
  {
    this->look();
    // speeds first, then the places with the new speeds
    x_.load.v += dt * rate_.load.v, x_.load.w += dt * rate_.load.w;
    x_.load.p += dt * x_.load.v, x_.load.q = (x_.load.q * turnBy(dt * x_.load.w)).normalized();
    for (int i = 0; i < 4; ++i) {
      x_.uav[i].v += dt * rate_.uav[i].v, x_.uav[i].p += dt * x_.uav[i].v;
    }
    Eigen::Matrix<double, kMoves, kN> f = dt * slope_;
    f.leftCols<kMoves>().diagonal().array() += 1;
    f.middleRows<3>(0) += dt * f.middleRows<3>(3);
    f.middleRows<3>(6) += dt * dt * slope_.middleRows<3>(9);
    for (int i = 0; i < 4; ++i) {
      f.middleRows<3>(uav(i)) += dt * f.middleRows<3>(uav(i) + 3);
    }
    Vector keep = Vector::Ones();
    keep.segment<3>(aForce).setConstant(std::exp(-dt / k_.force_time));
    keep.segment<3>(aWind).setConstant(std::exp(-dt / k_.wind_time));
    d_.wind *= keep[aWind];
    keep.segment<12>(aShove).setConstant(std::exp(-dt / 20.0));
    keep.segment<12>(aFelt).setConstant(std::exp(-dt / k_.felt_time));
    keep.segment<12>(aPlace).setConstant(std::exp(-dt / k_.place_time));
    d_.force *= keep[aForce];
    for (int i = 0; i < 4; ++i) {
      d_.shove[i] *= keep[aShove], felt_[i] *= keep[aFelt], place_[i] *= keep[aPlace];
    }
    const Eigen::Matrix<double, kMoves, kN> fp = f * p_;
    constexpr int                           kRest = kN - kMoves;
    p_.topLeftCorner<kMoves, kMoves>().noalias() = fp * f.transpose();
    const Eigen::Matrix<double, kMoves, kRest> side = fp.rightCols<kRest>() * keep.tail<kRest>().asDiagonal();
    p_.topRightCorner<kMoves, kRest>() = side;
    p_.bottomLeftCorner<kRest, kMoves>() = side.transpose();
    p_.bottomRightCorner<kRest, kRest>() = keep.tail<kRest>().asDiagonal() * p_.bottomRightCorner<kRest, kRest>() * keep.tail<kRest>().asDiagonal();
    const auto add = [&](int at, int count, double walk) { p_.diagonal().segment(at, count).array() += walk * walk * dt; };
    add(3, 3, k_.load_v), add(9, 3, k_.load_w);
    for (int i = 0; i < 4; ++i) {
      add(uav(i) + 3, 3, k_.uav_v);
    }
    for (int i = 0; i < 4; ++i) {  // without its cell, what an accelerometer feels has to tell how hard the cable pulls
      add(aFelt + 3 * i, 3, blind_[i] ? k_.felt_blind : k_.felt);
    }
    add(aMass, 1, k_.mass), add(aWind, 2, k_.wind * std::sqrt(2 / k_.wind_time)), add(aWind + 2, 1, k_.rise * std::sqrt(2 / k_.wind_time)), add(aForce, 3, k_.force), add(aSoft, 1, 1e-6), add(aLonger, 4, k_.longer);
    add(aShove, 12, k_.shove), add(aFactor, 4, 1e-3), add(aCell, 4, k_.cell), add(aBlades, 2, k_.blades_walk), add(aPlace, 12, k_.place * std::sqrt(2 / k_.place_time));
  }

  void correct(const Heard& h, double dt)
  {
    for (int i = 0; i < 4; ++i) {  // where an aircraft points and how fast it turns is taken as it says
      x_.uav[i].q = h.uavs[i].state.attitude, x_.uav[i].w = h.uavs[i].state.rate;
      x_.push[i] = this->pushOf(i, h.uavs[i].felt);
      blind_[i] = !h.uavs[i].tension;
      if (h.uavs[i].tension) {
        pulls_[i] = *h.uavs[i].tension - cell_[i];
      } else {  // what its accelerometer feels beyond its rotors and the air
        const Vehicle& vehicle = model_.vehicle();
        const Body&    b = x_.uav[i];
        const Vec3     along = x_.load.p + x_.load.q * vehicle.load_hooks[i] - b.p - b.q * vehicle.uav_hook;
        const Vec3     rest = vehicle.uav_mass * (b.q * h.uavs[i].felt.accelerometer) - x_.push[i].thrust * (b.q * Vec3::UnitZ()) - this->blades(b) - felt_[i] -
                          vehicle.drag(vehicle.uav_area, b.v, d_.wind);
        pulls_[i] = pulls_[i].value_or(5.0) + std::min(1.0, dt / 0.01) * (rest.dot(along.normalized()) - pulls_[i].value_or(5.0));
      }
    }
    this->look();
    change_.setZero();
    for (int i = 0; i < 4; ++i) {
      const UavState& u = h.uavs[i].state;
      // what an accelerometer feels is not moved by a tilt that is taken wrongly, which is what the shove stands for
      const Eigen::Matrix3d turn = u.attitude.toRotationMatrix();
      const Vec3            felt = turn * h.uavs[i].felt.accelerometer - Vec3(0, 0, model_.vehicle().gravity) - (rate_.uav[i].v - d_.shove[i] / model_.vehicle().uav_mass);
      // Something pushes the aircraft itself, of a sudden. The cable counts as the cell has it
      Vec3 beyond = felt;
      if (h.uavs[i].tension) {
        const Vec3 along = x_.load.p + x_.load.q * model_.vehicle().load_hooks[i] - x_.uav[i].p - turn * model_.vehicle().uav_hook;
        beyond -= (std::max(0.0, *h.uavs[i].tension - cell_[i]) - tension_[i]) / model_.vehicle().uav_mass * along.normalized();
      }
      knock_[i] += std::min(1.0, dt / k_.surprise_time) * (beyond - knock_[i]);
      const bool knocked = knock_[i].norm() > k_.knock;
      if (knocked || h.uavs[i].tension.value_or(5.0) < 0.5) {
        alarm_ = h.time;
      }
      if (knocked) {
        p_.diagonal().segment<3>(aFelt + 3 * i).array() += dt / 0.01 * (model_.vehicle().uav_mass * knock_[i]).squaredNorm();
      }
      for (int k = 0; k < 3; ++k) {
        Row place = Row::Zero();
        place[uav(i) + k] = 1, place[aPlace + 3 * i + k] = 1;
        this->row(place, u.position[k] - x_.uav[i].p[k] - place_[i][k], k_.r_uav_p, 1e9);
        this->one(uav(i) + 3 + k, u.velocity[k] - x_.uav[i].v[k], k_.r_uav_v);
        Row a = slope_.row(uav(i) + 3 + k);
        a.segment<3>(aShove + 3 * i).setZero();
        this->row(a, felt[k], k_.r_uav_a, 4.0);
      }
      if (h.uavs[i].tension) {
        Row t = tight_[i];
        t[aCell + i] = 1;
        if (*pulls_[i] > 0.5 || tension_[i] > 0)
        this->row(t, *h.uavs[i].tension - cell_[i] - tension_[i], k_.r_tension, k_.cell_most);
      }
    }
    if (h.load) {
      const State& s = *h.load;
      const Vec3   p = part(s, at::position) - x_.load.p, v = part(s, at::velocity) - x_.load.v, w = part(s, at::body_rate) - x_.load.w;
      const Vec3   turn = rotationVector(x_.load.q.conjugate() * attitude(s).normalized());
      const Vec3   felt = (part(s, at::velocity) - last_load_) / std::max(h.time - last_time_, 1e-3) - rate_.load.v;
      // A push comes all at once. When the load is accelerated by more than the model has for some milliseconds, the force on it is open again.
      // By the cells, for a cable that is longer than thought pulls wrongly in the model.
      Vec3 beyond = felt;
      for (int i = 0; i < 4; ++i) {
        if (h.uavs[i].tension) {
          const Body& b = x_.uav[i];
          const Vec3  along = x_.load.p + x_.load.q * model_.vehicle().load_hooks[i] - b.p - b.q * model_.vehicle().uav_hook;
          beyond += (std::max(0.0, *h.uavs[i].tension - cell_[i]) - tension_[i]) / (model_.vehicle().load_mass * (1 + d_.mass)) * along.normalized();
        }
      }
      surprise_ += std::min(1.0, dt / k_.surprise_time) * (beyond - surprise_);
      if (surprise_.norm() > k_.surprise) {
        alarm_ = h.time;
        const Vec3 open = model_.vehicle().load_mass * (1 + d_.mass) * surprise_;
        p_.diagonal().segment<3>(aForce).array() += dt / 0.01 * open.squaredNorm();
      }
      const double off = this->impossible(h), doubt = k_.doubt > 0 ? std::max(1.0, off * off / (k_.doubt * k_.doubt)) : 1.0;
      for (int k = 0; k < 3; ++k) {
        // While something happens that the model has not, the load's own estimator is the better witness: it feels the load
        const bool odd = h.time - alarm_ < k_.alarm;
        this->one(k, p[k], doubt * (odd ? k_.odd_load_p : k_.r_load_p), odd ? 1e9 : 3.0);
        this->one(3 + k, v[k], doubt * (odd ? k_.odd_load_v : k_.r_load_v), odd ? 1e9 : 3.0);
        this->one(6 + k, turn[k], k_.r_load_q, 3.0);
        this->one(9 + k, w[k], k_.r_load_w, 5.0);
        if (h.time - last_time_ < 2.5 * dt) {
          this->row(slope_.row(3 + k), felt[k], k_.r_load_a, 3.0);
        }
      }
      last_load_ = part(s, at::velocity), last_time_ = h.time;
    }
    this->move(change_);
  }

public:
  /// How far the load's estimator is from what four cables allow: no taut cable is much longer or shorter than the file says, and no slack one longer. A cell that
  /// lies leads that estimator astray, and it does not say so. One alone that is slack and too long is no contradiction: it is broken.
  double impossible(const Heard& h) const
  {
    const Vehicle& vehicle = model_.vehicle();
    double         most = 0, loose = 0;
    for (int i = 0; i < 4; ++i) {
      const UavState& u = h.uavs[i].state;
      const double length = (part(*h.load, at::position) + attitude(*h.load) * vehicle.load_hooks[i] - u.position - u.attitude * vehicle.uav_hook).norm();
      const double off = length - vehicle.cable_length - 0.5 * std::max(0.0, pulls_[i].value_or(0.0)) / vehicle.cable_stiffness;
      if (pulls_[i].value_or(0.0) > 1.0) {
        most = std::max(most, std::abs(off));
      } else {
        most = std::max(most, std::min(loose, off)), loose = std::max(loose, off);
      }
    }
    return most;
  }

private:
  /// A measurement of one error.
  void one(int j, double off, double deviation, double most = 1e9)
  {
    const Vector ph = p_.col(j);
    this->use(ph, ph[j], off - change_[j], deviation, most);
  }
  template<class R>
  void row(const R& h, double off, double deviation, double most)
  {
    Vector ph = Vector::Zero();
    for (int j = 0; j < kN; ++j) {
      if (h[j] != 0) {
        ph += h[j] * p_.col(j);
      }
    }
    this->use(ph, h.dot(ph), off - h.dot(change_), deviation, most);
  }
  /// One that is further off than @p most of its deviations counts for less, as Huber has it.
  void use(const Vector& ph, double hph, double off, double deviation, double most)
  {
    const double r = deviation * deviation * std::max(1.0, std::abs(off) / (most * std::sqrt(deviation * deviation + hph)));
    const Vector gain = ph / (hph + r);
    change_ += off * gain;
    p_.noalias() -= gain * ph.transpose();
  }

  void move(const Vector& e)
  {
    x_.load.p += e.segment<3>(0), x_.load.v += e.segment<3>(3), x_.load.q = (x_.load.q * turnBy(e.segment<3>(6))).normalized(), x_.load.w += e.segment<3>(9);
    for (int i = 0; i < 4; ++i) {
      x_.uav[i].p += e.segment<3>(uav(i)), x_.uav[i].v += e.segment<3>(uav(i) + 3);
      d_.longer[i] = std::clamp(d_.longer[i] + e[aLonger + i], -0.05, 0.05);
      d_.shove[i] += e.segment<3>(aShove + 3 * i);
      felt_[i] += e.segment<3>(aFelt + 3 * i), place_[i] += e.segment<3>(aPlace + 3 * i);
      const double before = factor_[i];
      factor_[i] = std::clamp(factor_[i] + e[aFactor + i], 0.7, 1.3), cell_[i] += e[aCell + i];
      x_.push[i].thrust *= factor_[i] / before, x_.push[i].torque *= factor_[i] / before;
    }
    d_.mass = std::clamp(d_.mass + e[aMass], -0.8, 2.0);
    blades_ += e.segment<2>(aBlades);
    d_.wind += e.segment<3>(aWind), d_.force += e.segment<3>(aForce);
    d_.soft = std::clamp(d_.soft + e[aSoft], 0.00005 - 1 / kStiffness, 0.0025 - 1 / kStiffness);
  }

  struct Tuning
  {
    double force_time = knob("f_force_time", 3.0);
    double doubt = knob("f_doubt", 0.05);  // m
    double blades = knob("f_blades", 0.5), blades_walk = knob("f_blades_walk", 0.01);  // N s/m
    double longer = knob("f_longer_walk", 2e-3), cell_most = knob("cell_most", 1e3);
    double felt_time = knob("f_felt_time", 2.0), felt = knob("f_felt", 12.0), felt_blind = knob("f_felt_blind", 1.5);        // s, N per root second
    double place = knob("f_place", 0.005), place_time = knob("f_place_time", 3.0);  // m, s
    double alarm = knob("f_alarm", 0.4), odd_load_p = knob("odd_load_p", 0.03), odd_load_v = knob("odd_load_v", 0.04);
    double surprise = knob("f_surprise", 3.0), surprise_time = knob("f_surprise_time", 0.01), knock = knob("f_knock", 1.0);  // m/s^2, s
    // walks, per root second
    double load_v = knob("f_load_v", 0.02), load_w = knob("f_load_w", 0.3), uav_v = knob("f_uav_v", 0.01), mass = knob("f_mass", 0.003), wind = knob("f_wind", 3.0), rise = knob("f_rise", 0.3), wind_time = knob("f_wind_time", 20.0),
           force = knob("f_force", 0.3), shove = knob("f_shove", 0.1), cell = knob("f_cell", 0.02);
    // deviations of one sample
    double r_uav_p = knob("r_uav_p", 0.1), r_uav_v = knob("r_uav_v", 0.16), r_uav_a = knob("r_uav_a", 0.15), r_tension = knob("r_tension", 1.0), r_load_p = knob("r_load_p", 0.15),
           r_load_v = knob("r_load_v", 0.3), r_load_q = knob("r_load_q", 0.05), r_load_w = knob("r_load_w", 0.1), r_load_a = knob("r_load_a", 0.7);
  };

  Model                                 model_;
  Tuning                                k_;
  bool                                  started_{false};
  double                                time_{0}, last_time_{0}, alarm_{-1e9};  ///< alarm_: when last something happened that the model has not
  Vec3                                  last_load_{Vec3::Zero()};
  std::array<Vec3, 4>                   felt_{}, place_{};  ///< N, on an aircraft, that its accelerometer feels and the model has not; m, by which its fixes are off
  std::array<Vec3, 4>                   knock_{Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), Vec3::Zero()};
  Vec3                                  surprise_{Vec3::Zero()};  ///< m/s^2: what the load feels beyond the model, smoothed
  World                                 x_;
  Unknown                               d_;
  std::array<std::optional<double>, 4>  pulls_{};  ///< N, as the cells have it, or else the accelerometers
  std::array<bool, 4>                   blind_{};
  Eigen::Vector2d                       blades_{Eigen::Vector2d::Zero()};  ///< N s/m, across and along the axis of the rotors
  std::array<double, 4>                 factor_{1, 1, 1, 1}, cell_{}, tension_{};
  Square                                p_{Square::Zero()};
  Eigen::Matrix<double, kMoves, kN>     slope_;
  std::array<Row, 4>                    tight_;
  Model::Rates                          rate_{};
  Vector                                change_{Vector::Zero()};
};

}  // namespace slung_load::lab::riccati
