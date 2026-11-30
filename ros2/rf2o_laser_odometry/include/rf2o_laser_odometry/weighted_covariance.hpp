#ifndef RF2O_LASER_ODOMETRY__WEIGHTED_COVARIANCE_HPP_
#define RF2O_LASER_ODOMETRY__WEIGHTED_COVARIANCE_HPP_

#include <cmath>

#include <eigen3/Eigen/Dense>

namespace rf2o
{

inline bool weightedResidualCovariance(
  const Eigen::Matrix3f& normal_inverse,
  const Eigen::VectorXf& weighted_residual,
  const float rate_scale,
  Eigen::Matrix3f& covariance)
{
  if (!normal_inverse.allFinite() ||
      !weighted_residual.allFinite() ||
      weighted_residual.size() <= 3 ||
      !std::isfinite(rate_scale) ||
      rate_scale <= 0.0f)
  {
    return false;
  }

  const float residual_sum_squares = weighted_residual.squaredNorm();
  const float degrees_of_freedom =
    static_cast<float>(weighted_residual.size() - 3);
  const float scale_squared = rate_scale * rate_scale;
  if (!std::isfinite(residual_sum_squares) ||
      !std::isfinite(scale_squared))
  {
    return false;
  }

  const Eigen::Matrix3f symmetric_inverse =
    0.5f * (normal_inverse + normal_inverse.transpose()).eval();
  covariance = symmetric_inverse *
    (residual_sum_squares / degrees_of_freedom) * scale_squared;
  covariance = 0.5f * (covariance + covariance.transpose()).eval();
  return covariance.allFinite();
}

}  // namespace rf2o

#endif  // RF2O_LASER_ODOMETRY__WEIGHTED_COVARIANCE_HPP_
