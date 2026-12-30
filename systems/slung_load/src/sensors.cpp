#include "slung_load/sensors.h"

#include <cmath>

namespace slung_load {

Sensors::Sensors(const Plant& plant, const Vehicle& vehicle, const Effects& effects)
  : plant_(plant), noise_(effects.noise ? vehicle.noise : SensorNoise{}), cell_(effects.cell), random_(effects.seed + 1000000),
    harsh_(effects.harsh), harsh_random_(effects.seed + 3000000)
{
  for (int i = 0; i < kUavs; ++i) {
    wander_[i] = harsh_.fix_wander * harsh_random_.normal3();
    range_off_[i] = harsh_.range_off * harsh_random_.normal();
    for (double& each : speed_part_[i]) {
      each = 1.0 + harsh_.speed_off * harsh_random_.normal();
    }
  }
  for (int body = 0; body <= kUavs; ++body) {
    gyro_bias_[body] = noise_.gyro_bias * random_.normal3();
    accelerometer_bias_[body] = noise_.accelerometer_bias * random_.normal3();
  }
}

Imu Sensors::imu(int body)
{
  const Vec3 rate = body == 0 ? part(plant_.formation(), at::body_rate) : plant_.uav(body - 1).rate;
  return {rate + gyro_bias_[body] + noise_.gyro * random_.normal3(),
          plant_.specificForce(body) + accelerometer_bias_[body] + noise_.accelerometer * random_.normal3()};
}

Imu Sensors::uavImu(int i)
{
  Imu sample = imu(i + 1);
  if (harsh_.imu_noise > 1.0) {
    const double more = std::sqrt(harsh_.imu_noise * harsh_.imu_noise - 1.0);
    sample.gyro += more * noise_.gyro * harsh_random_.normal3();
    sample.accelerometer += more * noise_.accelerometer * harsh_random_.normal3();
  }
  return sample;
}

Imu Sensors::loadImu()
{
  return imu(0);
}

Fix Sensors::fix(int i)
{
  const UavState uav = plant_.uav(i);
  const Vec3     nose = uav.attitude * Vec3::UnitX();
  if (harsh_.fix_wander > 0.0) {
    constexpr double kFixes = 0.02, kTime = 20.0;  // s
    const double     keep = std::exp(-kFixes / kTime);
    wander_[i] = keep * wander_[i] + harsh_.fix_wander * std::sqrt(1.0 - keep * keep) * harsh_random_.normal3();
  }
  return {uav.position + wander_[i] + noise_.position * random_.normal3(), uav.velocity + noise_.velocity * random_.normal3(),
          std::atan2(nose.y(), nose.x()) + noise_.heading * random_.normal()};
}

double Sensors::range(int i)
{
  return plant_.length(i) + range_off_[i] + noise_.range * random_.normal();
}

double Sensors::tension(int i)
{
  const double says = plant_.tension(i) + noise_.tension * random_.normal();
  const double now = plant_.time() + 1e-9;
  return i == 0 && cell_ && now >= cell_->from && now < cell_->until ? cell_->factor * says + cell_->offset : says;
}

Rotors Sensors::rotorSpeeds(int i) const
{
  Rotors says = plant_.rotorSpeeds(i);
  for (size_t r = 0; r < says.size(); ++r) {
    says[r] *= speed_part_[i][r];
  }
  return says;
}

}  // namespace slung_load
