#include "slung_load/sensors.h"

#include <cmath>

namespace slung_load {

Sensors::Sensors(const Plant& plant, const Vehicle& vehicle, const Effects& effects)
  : plant_(plant), noise_(effects.noise ? vehicle.noise : SensorNoise{}), cell_(effects.cell), random_(effects.seed + 1000000)
{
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
  return imu(i + 1);
}

Imu Sensors::loadImu()
{
  return imu(0);
}

Fix Sensors::fix(int i)
{
  const UavState uav = plant_.uav(i);
  const Vec3     nose = uav.attitude * Vec3::UnitX();
  return {uav.position + noise_.position * random_.normal3(), uav.velocity + noise_.velocity * random_.normal3(),
          std::atan2(nose.y(), nose.x()) + noise_.heading * random_.normal()};
}

double Sensors::range(int i)
{
  return plant_.length(i) + noise_.range * random_.normal();
}

double Sensors::tension(int i)
{
  const double says = plant_.tension(i) + noise_.tension * random_.normal();
  const double now = plant_.time() + 1e-9;
  return i == 0 && cell_ && now >= cell_->from && now < cell_->until ? cell_->factor * says + cell_->offset : says;
}

Rotors Sensors::rotorSpeeds(int i) const
{
  return plant_.rotorSpeeds(i);
}

}  // namespace slung_load
