#include "rf2o_laser_odometry/normal_matrix_condition.hpp"
#include "rf2o_laser_odometry/bounded_scan_queue.hpp"
#include "rf2o_laser_odometry/pyramid_angle.hpp"
#include "rf2o_laser_odometry/scan_validation.hpp"
#include "rf2o_laser_odometry/weighted_covariance.hpp"
#include "rf2o_laser_odometry/motion_confidence.hpp"

#include <deque>
#include <gtest/gtest.h>

TEST(NormalMatrixCondition, AcceptsFullRankScaledSystem)
{
  Eigen::Matrix3f normal;
  normal << 4.0f, 0.0f, 0.0f,
            0.0f, 9.0f, 0.0f,
            0.0f, 0.0f, 16.0f;

  const auto result = rf2o::checkNormalMatrixCondition(normal);
  EXPECT_TRUE(result.numerically_full_rank);
  EXPECT_NEAR(result.condition_number, 1.0f, 1e-6f);
}

TEST(NormalMatrixCondition, RejectsRankDeficientSystem)
{
  Eigen::Matrix3f normal;
  normal << 1.0f, 1.0f, 0.0f,
            1.0f, 1.0f, 0.0f,
            0.0f, 0.0f, 1.0f;

  EXPECT_FALSE(rf2o::checkNormalMatrixCondition(normal).numerically_full_rank);
}

TEST(NormalMatrixCondition, RejectsNonFiniteSystem)
{
  Eigen::Matrix3f normal = Eigen::Matrix3f::Identity();
  normal(1, 1) = std::numeric_limits<float>::quiet_NaN();

  EXPECT_FALSE(rf2o::checkNormalMatrixCondition(normal).numerically_full_rank);
}

TEST(BoundedScanQueue, PreservesOrderUntilCapacity)
{
  std::deque<int> queue;
  EXPECT_EQ(rf2o::enqueueBoundedScan(queue, 1, 3), 0U);
  EXPECT_EQ(rf2o::enqueueBoundedScan(queue, 2, 3), 0U);
  EXPECT_EQ(rf2o::enqueueBoundedScan(queue, 3, 3), 0U);

  ASSERT_EQ(queue.size(), 3U);
  EXPECT_EQ(queue[0], 1);
  EXPECT_EQ(queue[1], 2);
  EXPECT_EQ(queue[2], 3);
}

TEST(BoundedScanQueue, DropsStaleQueueAndKeepsNewestOnOverflow)
{
  std::deque<int> queue{1, 2, 3};
  EXPECT_EQ(rf2o::enqueueBoundedScan(queue, 4, 3), 3U);

  ASSERT_EQ(queue.size(), 1U);
  EXPECT_EQ(queue.front(), 4);
}

TEST(PyramidAngles, UsesOriginalBeamAnglesAtCoarseLevels)
{
  constexpr unsigned int beam_count = 260;
  constexpr unsigned int level = 4;
  constexpr unsigned int coarse_index = 16;
  const float angle_min = -3.14159265358979323846f;
  const float angle_increment =
    (2.0f * 3.14159265358979323846f) / (beam_count - 1);
  const unsigned int original_index = coarse_index * (1U << level);

  EXPECT_NEAR(
    rf2o::pyramidBeamAngle(angle_min, angle_increment, coarse_index, level),
    angle_min + original_index * angle_increment,
    1e-6f);
  EXPECT_LT(
    rf2o::pyramidBeamAngle(angle_min, angle_increment, coarse_index, level),
    -angle_min);
  EXPECT_NEAR(
    rf2o::pyramidAngularStep(angle_increment, level),
    angle_increment * (1U << level),
    1e-6f);
}

TEST(ScanValidation, PreservesValidRangesAndMasksInvalidReturns)
{
  const std::vector<float> scan_ranges{
    0.1f, 1.0f, 8.0f, 0.0f, 8.1f,
    std::numeric_limits<float>::infinity(),
    std::numeric_limits<float>::quiet_NaN()};

  Eigen::MatrixXf sanitized;
  ASSERT_TRUE(rf2o::populateSanitizedRanges(scan_ranges, 0.1f, 8.0f, sanitized));
  ASSERT_EQ(sanitized.size(), 7);
  EXPECT_FLOAT_EQ(sanitized(0), 0.1f);
  EXPECT_FLOAT_EQ(sanitized(1), 1.0f);
  EXPECT_FLOAT_EQ(sanitized(2), 8.0f);
  for (Eigen::Index index = 3; index < sanitized.size(); ++index) {
    EXPECT_FLOAT_EQ(sanitized(index), 0.0f);
  }
}

TEST(ScanValidation, RejectsInvalidMetadataAndChangedAngularGeometry)
{
  EXPECT_TRUE(rf2o::validLaserScanMetadata(-1.0f, 0.1f, 0.1f, 8.0f));
  EXPECT_TRUE(rf2o::sameLaserAngleGeometry(-1.0f, -1.0f));
  EXPECT_FALSE(rf2o::sameLaserAngleGeometry(0.1f, 0.11f));
  EXPECT_FALSE(rf2o::validLaserScanMetadata(-1.0f, 0.1f, 0.1f, 0.1f));
}

TEST(WeightedResidualCovariance, UsesFinalWeightedResidualAndRateScale)
{
  Eigen::Matrix3f normal_inverse = Eigen::Matrix3f::Identity();
  Eigen::VectorXf residual(5);
  residual << 1.0f, -1.0f, 2.0f, -2.0f, 1.0f;
  Eigen::Matrix3f covariance;

  ASSERT_TRUE(rf2o::weightedResidualCovariance(
    normal_inverse, residual, 2.0f, covariance));
  const float expected_variance =
    residual.squaredNorm() / 2.0f * 4.0f;
  EXPECT_NEAR(covariance(0, 0), expected_variance, 1e-6f);
  EXPECT_NEAR(covariance(1, 1), expected_variance, 1e-6f);
  EXPECT_NEAR(covariance(2, 2), expected_variance, 1e-6f);
  EXPECT_TRUE(covariance.isApprox(covariance.transpose(), 1e-6f));
}

TEST(WeightedResidualCovariance, RejectsInsufficientOrInvalidEvidence)
{
  Eigen::Matrix3f normal_inverse = Eigen::Matrix3f::Identity();
  Eigen::VectorXf residual(3);
  residual.setOnes();
  Eigen::Matrix3f covariance;

  EXPECT_FALSE(rf2o::weightedResidualCovariance(
    normal_inverse, residual, 1.0f, covariance));
  residual.resize(4);
  residual.setOnes();
  EXPECT_FALSE(rf2o::weightedResidualCovariance(
    normal_inverse, residual, 0.0f, covariance));
}

TEST(MotionConfidence, UsesFullCovarianceAndAcceptsSmallObservableMotion)
{
  Eigen::Matrix3f covariance = Eigen::Matrix3f::Identity() * 1.0e-6f;
  Eigen::Vector3f increment(1.0e-4f, -1.0e-4f, 1.0e-4f);
  float confidence = 0.0f;

  ASSERT_TRUE(rf2o::motionMahalanobisSquared(
    increment, covariance, 0.1f, confidence));
  EXPECT_NEAR(confidence, 3.0f, 1e-5f);
  EXPECT_LT(confidence, 2000.0f);
}

TEST(MotionConfidence, RejectsUnobservableMotionAndInvalidCovariance)
{
  Eigen::Matrix3f covariance = Eigen::Matrix3f::Identity() * 1.0e-6f;
  Eigen::Vector3f increment(1.0e-1f, 0.0f, 1.0e-1f);
  float confidence = 0.0f;

  ASSERT_TRUE(rf2o::motionMahalanobisSquared(
    increment, covariance, 0.1f, confidence));
  EXPECT_GT(confidence, 2000.0f);

  covariance.setZero();
  EXPECT_FALSE(rf2o::motionMahalanobisSquared(
    increment, covariance, 0.1f, confidence));
}

