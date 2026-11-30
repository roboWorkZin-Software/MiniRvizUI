#ifndef RF2O_LASER_ODOMETRY__SCAN_VALIDATION_HPP_
#define RF2O_LASER_ODOMETRY__SCAN_VALIDATION_HPP_

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include <eigen3/Eigen/Dense>

namespace rf2o
{

inline bool validLaserScanMetadata(
  const float angle_min,
  const float angle_increment,
  const float range_min,
  const float range_max)
{
  return std::isfinite(angle_min) &&
         std::isfinite(angle_increment) &&
         angle_increment != 0.0f &&
         std::isfinite(range_min) &&
         range_min >= 0.0f &&
         std::isfinite(range_max) &&
         range_max > range_min;
}

inline bool sameLaserAngleGeometry(
  const float observed,
  const float expected)
{
  if (!std::isfinite(observed) || !std::isfinite(expected)) {
    return false;
  }
  const float scale = std::max(1.0f, std::max(std::abs(observed), std::abs(expected)));
  const float tolerance = 4.0f * std::numeric_limits<float>::epsilon() * scale;
  return std::abs(observed - expected) <= tolerance;
}

inline bool populateSanitizedRanges(
  const std::vector<float>& source_ranges,
  const float range_min,
  const float range_max,
  Eigen::MatrixXf& ranges)
{
  if (source_ranges.empty() ||
      !std::isfinite(range_min) ||
      range_min < 0.0f ||
      !std::isfinite(range_max) ||
      range_max <= range_min)
  {
    return false;
  }

  ranges.resize(1, static_cast<Eigen::Index>(source_ranges.size()));
  for (std::size_t index = 0; index < source_ranges.size(); ++index) {
    const float range = source_ranges[index];
    ranges(static_cast<Eigen::Index>(index)) =
      std::isfinite(range) && range >= range_min && range <= range_max ?
      range : 0.0f;
  }
  return true;
}

}  // namespace rf2o

#endif  // RF2O_LASER_ODOMETRY__SCAN_VALIDATION_HPP_
