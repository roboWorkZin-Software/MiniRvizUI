#include "rf2o_laser_odometry/normal_matrix_condition.hpp"
#include "rf2o_laser_odometry/bounded_scan_queue.hpp"
#include "rf2o_laser_odometry/pyramid_angle.hpp"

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
