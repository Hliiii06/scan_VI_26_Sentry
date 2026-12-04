#include <bspline_opt/reference_path_cost.h>
#include <gtest/gtest.h>

TEST(ReferencePathCost, SamplesOrderedRouteAndKeepsCornersAndHeight)
{
  const std::vector<Eigen::Vector3d> route{{0, 0, 1}, {0, 0, 1}, {1, 0, 1}, {1, 1, 1}};
  const auto samples = scan_planner::resampleReferencePath(route, 5);
  ASSERT_EQ(samples.size(), 5u);
  EXPECT_TRUE(samples.front().isApprox(route.front()));
  EXPECT_TRUE(samples[1].isApprox(Eigen::Vector3d(0.5, 0, 1)));
  EXPECT_TRUE(samples[2].isApprox(Eigen::Vector3d(1, 0, 1)));
  EXPECT_TRUE(samples[3].isApprox(Eigen::Vector3d(1, 0.5, 1)));
  EXPECT_TRUE(samples.back().isApprox(route.back()));
}

TEST(ReferencePathCost, AnalyticGradientMatchesFiniteDifferences)
{
  const std::vector<Eigen::Vector3d> route{{0, 0, 0}, {1, 0, 0.5}, {1, 1, 0.5}};
  Eigen::MatrixXd controls(3, 10);
  for (int i = 0; i < controls.cols(); ++i)
    controls.col(i) = Eigen::Vector3d(0.15 * i, std::sin(0.3 * i), 0.1 * i);
  Eigen::MatrixXd gradient, unused;
  scan_planner::referencePathCost(controls, route, gradient);
  constexpr double epsilon = 1e-6;
  for (int i = 0; i < controls.cols(); ++i)
    for (int axis = 0; axis < 3; ++axis)
    {
      auto plus = controls, minus = controls;
      plus(axis, i) += epsilon;
      minus(axis, i) -= epsilon;
      const double numerical = (scan_planner::referencePathCost(plus, route, unused) -
                                scan_planner::referencePathCost(minus, route, unused)) /
                               (2 * epsilon);
      EXPECT_NEAR(gradient(axis, i), numerical, 1e-6);
    }
}

TEST(ReferencePathCost, EmptyGuideDoesNotAffectOtherNavigationModes)
{
  Eigen::MatrixXd gradient;
  const double cost = scan_planner::referencePathCost(Eigen::MatrixXd::Ones(3, 8), {}, gradient);
  EXPECT_DOUBLE_EQ(cost, 0.0);
  EXPECT_TRUE(gradient.isZero());
}

TEST(ReferencePathCost, RefinementKeepsNonuniformCollisionFreeKnotPositions)
{
  Eigen::MatrixXd controls(3, 8);
  controls << 0, 0, 0.1, 0.5, 1.4, 1.9, 2, 2,
              0, 0, 0.3, 0.7, 0.8, 0.3, 0, 0,
              0, 0, 0,   0,   0,   0,   0, 0;
  std::vector<Eigen::Vector3d> safe_reference;
  for (int i = 1; i + 1 < controls.cols(); ++i)
    safe_reference.push_back((controls.col(i - 1) + 4 * controls.col(i) + controls.col(i + 1)) / 6);
  Eigen::MatrixXd gradient;
  EXPECT_NEAR(scan_planner::referenceKnotCost(controls, safe_reference, gradient), 0, 1e-12);
  EXPECT_TRUE(gradient.isZero(1e-12));
  controls(1, 3) -= 0.5;  // Moving the detour toward the obstructed centerline must cost more.
  EXPECT_GT(scan_planner::referenceKnotCost(controls, safe_reference, gradient), 0.0);
}
