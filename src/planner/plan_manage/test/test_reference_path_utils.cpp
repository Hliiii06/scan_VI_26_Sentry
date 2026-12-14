#include <limits>

#include <gtest/gtest.h>

#include <plan_manage/reference_path_utils.h>

namespace
{

geometry_msgs::msg::PoseStamped pose(double x, double y, double z)
{
  geometry_msgs::msg::PoseStamped result;
  result.pose.position.x = x;
  result.pose.position.y = y;
  result.pose.position.z = z;
  result.pose.orientation.w = 1.0;
  return result;
}

TEST(ReferencePathUtils, RejectsEmptyAndSinglePointPaths)
{
  std::vector<Eigen::Vector3d> waypoints;
  std::string error;
  nav_msgs::msg::Path path;
  EXPECT_FALSE(scan_planner::prepareReferenceWaypoints(path, 0.4, 0.5, waypoints, &error));
  EXPECT_TRUE(waypoints.empty());

  path.poses.push_back(pose(0.0, 0.0, 0.0));
  EXPECT_FALSE(scan_planner::prepareReferenceWaypoints(path, 0.4, 0.5, waypoints, &error));
  EXPECT_TRUE(waypoints.empty());
}

TEST(ReferencePathUtils, DownsamplesInThreeDimensionsAndPreservesFinalPoint)
{
  nav_msgs::msg::Path path;
  path.poses = {
      pose(0.0, 0.0, 0.1),
      pose(0.0, 0.0, 0.1),
      pose(0.2, 0.0, 0.1),
      pose(0.4, 0.0, 0.1),
      pose(0.6, 0.0, 0.1),
      pose(0.7, 0.0, 0.1),
  };

  std::vector<Eigen::Vector3d> waypoints;
  ASSERT_TRUE(scan_planner::prepareReferenceWaypoints(path, 0.4, 0.5, waypoints));
  ASSERT_EQ(waypoints.size(), 3u);
  EXPECT_NEAR(waypoints.front().z(), 0.5, 1e-9);
  EXPECT_NEAR(waypoints[1].x(), 0.6, 1e-9);
  EXPECT_NEAR(waypoints.back().x(), 0.7, 1e-9);
  EXPECT_NEAR(waypoints.back().z(), 0.5, 1e-9);

  path.poses = {pose(1.0, 2.0, 0.0), pose(1.0, 2.0, 0.6)};
  ASSERT_TRUE(scan_planner::prepareReferenceWaypoints(path, 0.4, 0.5, waypoints));
  ASSERT_EQ(waypoints.size(), 2u);
  EXPECT_NEAR(waypoints.back().z(), 1.0, 1e-9);
}

TEST(ReferencePathUtils, RejectsNonFiniteCoordinates)
{
  nav_msgs::msg::Path path;
  path.poses = {
      pose(0.0, 0.0, 0.0),
      pose(std::numeric_limits<double>::quiet_NaN(), 1.0, 0.0),
  };

  std::vector<Eigen::Vector3d> waypoints;
  EXPECT_FALSE(scan_planner::prepareReferenceWaypoints(path, 0.4, 0.5, waypoints));
  EXPECT_TRUE(waypoints.empty());
}

TEST(ReferencePathUtils, PreviewFollowsSparseCornerAndKeepsSlopeHeight)
{
  nav_msgs::msg::Path path;
  path.poses = {pose(2, 0, 0), pose(0, 0, 0), pose(0, 0, 0), pose(0, 4, 3)};
  scan_planner::PathPreview target;
  ASSERT_TRUE(scan_planner::previewReference(path, 0.15, {1, 0, 0.15}, 1.5, target));
  EXPECT_TRUE(target.position.isApprox(Eigen::Vector3d(0, 0.4, 0.45)));
  EXPECT_TRUE(target.tangent.isApprox(Eigen::Vector3d(0, 0.8, 0.6)));
  EXPECT_NEAR(target.remaining, 4.5, 1e-9);
  ASSERT_TRUE(scan_planner::previewReference(path, 0.15, {-0.1, 3.6, 2.85}, 1.5, target));
  EXPECT_TRUE(target.position.isApprox(Eigen::Vector3d(0, 4, 3.15)));
  EXPECT_TRUE(target.tangent.isZero());
  EXPECT_EQ(target.remaining, 0.0);
}

TEST(ReferencePathUtils, TurnLimitsLateralExitSpeedAndBrakesAcrossOutgoingLine)
{
  for (double sign : {-1.0, 1.0})
  {
    Eigen::Vector3d exit(0, sign * 0.5, 0.05), acc = Eigen::Vector3d::Zero();
    scan_planner::shapeTurn({-1.2, sign * 0.2}, {-0.4, 0}, 0.5, 0.5, 0.48, exit, acc);
    EXPECT_GT(sign * exit.y(), 0.0);
    EXPECT_LT(sign * exit.y(), 0.15);
    EXPECT_GT(acc.x(), 0.0);
    EXPECT_LE(acc.head<2>().norm(), 0.5);
    EXPECT_DOUBLE_EQ(exit.z(), 0.05);
  }
  Eigen::Vector3d exit(0.5, 0, 0), acc(0.2, 0, 0);
  scan_planner::shapeTurn({1.5, 0}, {0.4, 0}, 0.5, 0.5, 0.48, exit, acc);
  EXPECT_TRUE(exit.isApprox(Eigen::Vector3d(0.5, 0, 0)));
  EXPECT_TRUE(acc.isApprox(Eigen::Vector3d(0.2, 0, 0)));

  // A residual lateral speed near the axis must not induce a large reversal.
  exit << 0, 0.5, 0;
  acc.setZero();
  scan_planner::shapeTurn({-0.00001, 1.5}, {-0.01, 0.35}, 0.5, 0.5, 0.48, exit, acc);
  EXPECT_GT(acc.x(), 0.0);
  EXPECT_LE(acc.x() * 0.48, 0.010001);
}

}  // namespace
