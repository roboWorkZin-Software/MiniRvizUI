#ifndef RF2O_LASER_ODOMETRY__MOTION_CONFIDENCE_HPP_
#define RF2O_LASER_ODOMETRY__MOTION_CONFIDENCE_HPP_

#include <cmath>
#include <limits>

#include <eigen3/Eigen/Dense>

namespace rf2o
{

inline bool motionMahalanobisSquared(
  const Eigen::Vector3f& increment,
  const Eigen::Matrix3f& rate_covariance,
  const float scan_interval,
  float& confidence_squared)
{
  if (!increment.allFinite() ||
      !rate_covariance.allFinite() ||
      !std::isfinite(scan_interval) ||
      scan_interval <= 0.0f)
  {
    return false;
  }

  Eigen::Matrix3f increment_covariance =
    rate_covariance * (scan_interval * scan_interval);
  increment_covariance =
    0.5f * (increment_covariance + increment_covariance.transpose()).eval();
  if (!increment_covariance.allFinite()) {
    return false;
  }

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> eigensolver(
    increment_covariance, Eigen::EigenvaluesOnly);
  if (eigensolver.info() != Eigen::Success ||
      !eigensolver.eigenvalues().allFinite() ||
      eigensolver.eigenvalues()(0) <=
      std::numeric_limits<float>::epsilon() * eigensolver.eigenvalues()(2))
  {
    return false;
  }

  Eigen::LDLT<Eigen::Matrix3f> decomposition(increment_covariance);
  if (decomposition.info() != Eigen::Success ||
      !decomposition.isPositive())
  {
    return false;
  }

  const Eigen::Vector3f normalized =
    decomposition.solve(increment);
  if (decomposition.info() != Eigen::Success || !normalized.allFinite()) {
    return false;
  }

  confidence_squared = increment.dot(normalized);
  return std::isfinite(confidence_squared) && confidence_squared >= 0.0f;
}

}  // namespace rf2o

#endif  // RF2O_LASER_ODOMETRY__MOTION_CONFIDENCE_HPP_
