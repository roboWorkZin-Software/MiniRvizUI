#ifndef RF2O_LASER_ODOMETRY__PYRAMID_ANGLE_HPP_
#define RF2O_LASER_ODOMETRY__PYRAMID_ANGLE_HPP_

#include <cmath>

namespace rf2o
{

inline float pyramidAngularStep(const float angle_increment, const unsigned int level)
{
  return std::ldexp(angle_increment, static_cast<int>(level));
}

inline float pyramidBeamAngle(
  const float angle_min,
  const float angle_increment,
  const unsigned int beam_index,
  const unsigned int level)
{
  return angle_min + static_cast<float>(beam_index) *
    pyramidAngularStep(angle_increment, level);
}

}  // namespace rf2o

#endif  // RF2O_LASER_ODOMETRY__PYRAMID_ANGLE_HPP_
