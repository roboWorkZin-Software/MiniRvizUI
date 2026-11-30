#pragma once

#include <cmath>
#include <limits>

#include <eigen3/Eigen/Dense>

namespace rf2o {

struct NormalMatrixCondition
{
  bool numerically_full_rank = false;
  float condition_number = std::numeric_limits<float>::infinity();
};

inline NormalMatrixCondition checkNormalMatrixCondition(const Eigen::MatrixXf& normal_matrix)
{
  NormalMatrixCondition result;
  if (normal_matrix.rows() != 3 || normal_matrix.cols() != 3 ||
      !normal_matrix.allFinite())
  {
    return result;
  }

  Eigen::Matrix3f scaled = normal_matrix;
  const Eigen::Vector3f diagonal = scaled.diagonal();
  for (Eigen::Index i = 0; i < diagonal.size(); ++i)
  {
    if (!std::isfinite(diagonal(i)) || diagonal(i) <= 0.0f) {
      return result;
    }
  }

  const Eigen::Vector3f scale = diagonal.cwiseSqrt();
  for (Eigen::Index row = 0; row < 3; ++row)
  {
    for (Eigen::Index column = 0; column < 3; ++column)
    {
      scaled(row, column) /= scale(row) * scale(column);
    }
  }
  scaled = 0.5f * (scaled + scaled.transpose()).eval();

  Eigen::SelfAdjointEigenSolver<Eigen::Matrix3f> eigensolver(scaled);
  if (eigensolver.info() != Eigen::Success ||
      !eigensolver.eigenvalues().allFinite())
  {
    return result;
  }

  const float minimum_eigenvalue = eigensolver.eigenvalues()(0);
  const float maximum_eigenvalue = eigensolver.eigenvalues()(2);
  if (maximum_eigenvalue <= 0.0f ||
      minimum_eigenvalue <= std::numeric_limits<float>::epsilon() * maximum_eigenvalue)
  {
    return result;
  }

  result.numerically_full_rank = true;
  result.condition_number = maximum_eigenvalue / minimum_eigenvalue;
  return result;
}

}  // namespace rf2o
