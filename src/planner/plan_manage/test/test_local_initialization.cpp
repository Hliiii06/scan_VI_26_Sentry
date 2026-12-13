#include <gtest/gtest.h>
#include <ament_index_cpp/get_package_share_directory.hpp>
#include <plan_manage/initialization_utils.h>
#include <plan_manage/planner_manager.h>
#include <limits>

TEST(InitialPolyline, DuplicateAndStationarySamplesAreBounded)
{
  std::vector<Eigen::Vector3d> sampled;
  std::string error;
  EXPECT_FALSE(scan_planner::sampleInitialPolyline({}, 0.2, sampled, error));
  EXPECT_FALSE(scan_planner::sampleInitialPolyline({Eigen::Vector3d::Zero()}, 0.2, sampled, error));
  EXPECT_FALSE(scan_planner::sampleInitialPolyline(
      std::vector<Eigen::Vector3d>(20, Eigen::Vector3d::Zero()), 0.2, sampled, error));
  EXPECT_TRUE(sampled.empty());
  EXPECT_TRUE(scan_planner::sampleInitialPolyline(
      {{0, 0, 0}, {0, 0, 0}, {0.5, 0, 0}, {0.5, 0, 0}, {1, 0, 0}},
      0.2, sampled, error));
  EXPECT_GE(sampled.size(), 7u);
  EXPECT_TRUE(sampled.front().isApprox(Eigen::Vector3d::Zero()));
  EXPECT_TRUE(sampled.back().isApprox(Eigen::Vector3d(1, 0, 0)));
}

TEST(InitialPolyline, RejectsInvalidGeometryAndExcessiveAllocation)
{
  std::vector<Eigen::Vector3d> sampled;
  std::string error;
  EXPECT_FALSE(scan_planner::sampleInitialPolyline(
      {{0, 0, 0}, {std::numeric_limits<double>::quiet_NaN(), 0, 0}}, 0.2, sampled, error));
  EXPECT_FALSE(scan_planner::sampleInitialPolyline({{0, 0, 0}, {1, 0, 0}}, 1e-300, sampled, error));
  EXPECT_FALSE(scan_planner::sampleInitialPolyline({{0, 0, 0}, {1e100, 0, 0}}, 0.2, sampled, error));
  EXPECT_TRUE(sampled.empty());
}

TEST(GroundInitialization, RandomMidpointNeverAddsVerticalAvoidance)
{
  const Eigen::Vector3d start(0, 0, 0.2), goal(2, 0, 1.2);
  for (const int failures : {0, 1, 100})
    for (const double noise : {-0.5, 0.0, 0.5})
    {
      const auto point = scan_planner::groundRandomMidpoint(start, goal, noise, failures);
      EXPECT_TRUE(point.allFinite());
      EXPECT_DOUBLE_EQ(point.z(), 0.7);
      EXPECT_DOUBLE_EQ(point.x(), 1.0);
    }
  EXPECT_TRUE(scan_planner::groundRandomMidpoint(start, start, 0.5, 10).isApprox(start));
  const auto vertical = scan_planner::groundRandomMidpoint(start, {0, 0, 1.2}, 0.5, 10);
  EXPECT_TRUE(vertical.allFinite());
  EXPECT_DOUBLE_EQ(vertical.x(), 0.0);
  EXPECT_DOUBLE_EQ(vertical.y(), 0.0);
}

TEST(LocalInitialization, ExpiredTrajectoryUsesFreshPolynomialInsteadOfEmptyTail)
{
  rclcpp::init(0, nullptr);
  {
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "--params-file",
        ament_index_cpp::get_package_share_directory("scan_planner") + "/config/sentry_planner.yaml"});
    options.parameter_overrides({rclcpp::Parameter("manager.reference_path_tracking", false)});
    auto node = std::make_shared<rclcpp::Node>("scan_planner_node", "/sentry_sim", options);
    auto visualization = std::make_shared<scan_planner::PlanningVisualization>(node.get());
    scan_planner::SCANPlannerManager manager;
    manager.initPlanModules(node.get(), visualization);
    const Eigen::Vector3d start(0, 0, 0.2), goal(2, 0, 0.2), zero = Eigen::Vector3d::Zero();
    // Warm-up clears the function's first-call flag so the next call exercises reuse.
    ASSERT_TRUE(manager.reboundReplan(start, zero, zero, goal, zero, true, false));
    Eigen::MatrixXd stationary(3, 6);
    for (int i = 0; i < 6; ++i) stationary.col(i) = start;
    auto &old = manager.local_data_;
    old.position_traj_ = scan_planner::UniformBspline(stationary, 3, 0.1);
    old.velocity_traj_ = old.position_traj_.getDerivative();
    old.acceleration_traj_ = old.velocity_traj_.getDerivative();
    old.duration_ = old.position_traj_.getTimeSum();
    old.start_time_ = node->now() - rclcpp::Duration::from_seconds(old.duration_ + 2.0);
    EXPECT_TRUE(manager.reboundReplan(start, zero, zero, goal, zero, false, false));
    EXPECT_TRUE(manager.local_data_.position_traj_.getControlPoint().allFinite());
    EXPECT_GT(manager.local_data_.duration_, 0.0);
  }
  rclcpp::shutdown();
}

TEST(LocalInitialization, ShortTargetsAndChangingHeadingRemainFeasible)
{
  rclcpp::init(0, nullptr);
  {
    rclcpp::NodeOptions options;
    options.arguments({"--ros-args", "--params-file",
        ament_index_cpp::get_package_share_directory("scan_planner") + "/config/sentry_planner.yaml"});
    options.parameter_overrides({rclcpp::Parameter("manager.reference_path_tracking", false)});
    auto node = std::make_shared<rclcpp::Node>("scan_planner_node", "/sentry_sim", options);
    auto visualization = std::make_shared<scan_planner::PlanningVisualization>(node.get());
    scan_planner::SCANPlannerManager manager;
    manager.initPlanModules(node.get(), visualization);
    const Eigen::Vector3d start(0, 0, 0.2), zero = Eigen::Vector3d::Zero();
    for (const double distance : {0.151, 0.18, 0.2, 0.5, 1.0, 1.2, 1.8, 2.0})
    {
      SCOPED_TRACE(distance);
      const Eigen::Vector3d goal(distance, 0, 0.2);
      const bool success = manager.reboundReplan(start, zero, zero, goal, zero, true, false);
      EXPECT_TRUE(success);
      if (!success) continue;
      const auto &curve = manager.local_data_.position_traj_;
      for (double t = 0; t <= manager.local_data_.duration_; t += 0.05)
        EXPECT_NEAR(curve.evaluateDeBoorT(t).z(), start.z(), 1e-6);
    }
    // Check XY norm, including diagonal travel and an independently changing Z.
    ASSERT_TRUE(manager.reboundReplan(start, zero, zero, {1.02, 1.02, 0.4}, zero, true, false));
    auto &traj = manager.local_data_;
    auto jerk = traj.acceleration_traj_.getDerivative();
    for (int i = 0; i <= 1000; ++i)
    {
      const double t = traj.duration_ * i / 1000.0;
      EXPECT_LE(traj.velocity_traj_.evaluateDeBoorT(t).head<2>().norm(), 0.5 + 1e-8);
      EXPECT_LE(traj.acceleration_traj_.evaluateDeBoorT(t).head<2>().norm(), 0.5 + 1e-8);
      EXPECT_LE(jerk.evaluateDeBoorT(t).head<2>().norm(), 4.0 + 1e-8);
    }
    // Requesting random initialization must not create a vertical obstacle-avoidance trajectory.
    const bool randomized = manager.reboundReplan(start, zero, zero, {2, 0, 0.2}, zero, true, true);
    EXPECT_TRUE(randomized);
    if (randomized)
    {
      for (double t = 0; t <= manager.local_data_.duration_; t += 0.05)
        EXPECT_NEAR(manager.local_data_.position_traj_.evaluateDeBoorT(t).z(), start.z(), 1e-8);
    }
    // Changing targets while moving must remain feasible both forward and behind the current heading.
    for (const double direction : {-1.0, 1.0})
    {
      SCOPED_TRACE(direction);
      EXPECT_TRUE(manager.reboundReplan(start, {0.5, 0, 0}, zero,
                                       {direction, 0, 0.2}, zero, true, false));
    }
  }
  rclcpp::shutdown();
}
