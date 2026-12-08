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
