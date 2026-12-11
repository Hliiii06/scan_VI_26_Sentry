// #include <fstream>
#include <plan_manage/planner_manager.h>
#include <plan_manage/initialization_utils.h>
#include <chrono>
#include <thread>
#include <bspline_opt/reference_path_cost.h>

namespace scan_planner
{
  namespace
  {
    void applyLinearZReference(std::vector<Eigen::Vector3d> &points, const double start_z, const double target_z)
    {
      if (points.empty())
        return;

      if (points.size() == 1)
      {
        points.front()(2) = start_z;
        return;
      }

      std::vector<double> accumulated_xy_length(points.size(), 0.0);
      for (size_t i = 1; i < points.size(); ++i)
      {
        accumulated_xy_length[i] = accumulated_xy_length[i - 1] +
                                   (points[i].head<2>() - points[i - 1].head<2>()).norm();
      }

      const double total_xy_length = accumulated_xy_length.back();
      for (size_t i = 0; i < points.size(); ++i)
      {
        const double ratio = total_xy_length > 1e-6
                                 ? accumulated_xy_length[i] / total_xy_length
                                 : static_cast<double>(i) / static_cast<double>(points.size() - 1);
        points[i](2) = start_z + ratio * (target_z - start_z);
      }

      points.front()(2) = start_z;
      points.back()(2) = target_z;
    }
  } // namespace

  bool SCANPlannerManager::applyTerrainZReference(std::vector<Eigen::Vector3d> &points,
                                                  const double start_z, const double target_z,
                                                  int &out_of_grid_count)
  {
    out_of_grid_count = 0;
    if (points.empty())
      return true;
    if (points.size() == 1)
    {
      points.front()(2) = start_z;
      return ground_map_.contains(points.front()(0), points.front()(1));
    }

    // 线性参考：仅用于网格未覆盖的点（**不把未知区域当成延伸出去的可行驶地面**）
    std::vector<double> linear(points.size(), start_z);
    std::vector<double> accumulated(points.size(), 0.0);
    for (size_t i = 1; i < points.size(); ++i)
      accumulated[i] = accumulated[i - 1] + (points[i].head<2>() - points[i - 1].head<2>()).norm();
    const double total = accumulated.back();
    for (size_t i = 0; i < points.size(); ++i)
    {
      const double ratio = total > 1e-6 ? accumulated[i] / total
                                        : static_cast<double>(i) / static_cast<double>(points.size() - 1);
      linear[i] = start_z + ratio * (target_z - start_z);
    }

    for (size_t i = 0; i < points.size(); ++i)
    {
      const double x = points[i](0);
      const double y = points[i](1);
      if (!ground_map_.contains(x, y))
      {
        // **不把未知区域当成可行驶地面**：越界点回退到线性高度只是为了给出
        // 一个可诊断的中间结果，调用方必须据此拒绝整条轨迹。
        points[i](2) = linear[i];
        ++out_of_grid_count;
        continue;
      }
      points[i](2) = ground_map_.heightAt(x, y) + body_height_;
    }
    // 起点必须与当前状态连续，避免轨迹一开始就跳。
    points.front()(2) = start_z;
    return out_of_grid_count == 0;
  }

  bool SCANPlannerManager::applyTerrainZToControlPoints(Eigen::MatrixXd &ctrl_pts,
                                                        const char *stage)
  {
    if (!terrain_following_ || ctrl_pts.cols() == 0)
      return true;
    // 优化会改变 XY，因此必须在**优化之后**按新的 XY 重新查询地面高度，
    // 否则绕障后的轨迹 z 仍沿用优化前的位置，与模拟车体高度不一致。
    for (int i = 0; i < ctrl_pts.cols(); ++i)
    {
      const double x = ctrl_pts(0, i);
      const double y = ctrl_pts(1, i);
      if (!ground_map_.contains(x, y))
      {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                             "Rejecting %s trajectory: control point %d at (%.2f, %.2f) is "
                             "outside the known ground grid x[%.2f,%.2f] y[%.2f,%.2f]; "
                             "unknown ground is not treated as drivable",
                             stage, i, x, y, ground_map_.minX(), ground_map_.maxX(),
                             ground_map_.minY(), ground_map_.maxY());
        return false;
      }
    }
    for (int i = 0; i < ctrl_pts.cols(); ++i)
      ctrl_pts(2, i) = ground_map_.heightAt(ctrl_pts(0, i), ctrl_pts(1, i)) + body_height_;
    return true;
  }

  // SECTION interfaces for setup and query

  SCANPlannerManager::SCANPlannerManager() {}

  SCANPlannerManager::~SCANPlannerManager() { std::cout << "des manager" << std::endl; }

  void SCANPlannerManager::initPlanModules(rclcpp::Node *node, PlanningVisualization::Ptr vis)
  {
    node_ = node;
    /* read algorithm parameters */
    const auto get_double = [node](const std::string &name, double default_value) {
      if (!node->has_parameter(name)) node->declare_parameter<double>(name, default_value);
      return node->get_parameter(name).as_double();
    };
    // 地形跟随：与运动模拟器读同一个网格文件，保证两侧 z 语义一致。
    const auto get_string = [node](const std::string &name, const std::string &default_value) {
      if (!node->has_parameter(name)) node->declare_parameter<std::string>(name, default_value);
      return node->get_parameter(name).as_string();
    };
    const std::string ground_file = get_string("grid_map.ground_grid_file", "");
    body_height_ = get_double("grid_map.body_height", 0.125);
    if (!ground_file.empty())
    {
      if (!ground_map_.load(ground_file))
        throw std::runtime_error("grid_map.ground_grid_file could not be loaded: " + ground_file);
      terrain_following_ = true;
      RCLCPP_INFO(node->get_logger(),
                  "Planner terrain following ENABLED from %s: ground z in [%.3f, %.3f] m, "
                  "grid x[%.2f, %.2f] y[%.2f, %.2f], body height %.3f m; local trajectory z "
                  "will follow the same grid as the simulator",
                  ground_file.c_str(), ground_map_.minHeight(), ground_map_.maxHeight(),
                  ground_map_.minX(), ground_map_.maxX(), ground_map_.minY(), ground_map_.maxY(),
                  body_height_);
    }

    pp_.max_vel_ = get_double("manager.max_vel", -1.0);
    pp_.max_acc_ = get_double("manager.max_acc", -1.0);
    pp_.max_jerk_ = get_double("manager.max_jerk", -1.0);
    pp_.vel_tolerance_ = get_double("optimization.vel_tolerance", 1.0);
    pp_.acc_tolerance_ = get_double("optimization.acc_tolerance", 1.0);
    pp_.feasibility_tolerance_ = get_double("manager.feasibility_tolerance", 0.0);
    pp_.ctrl_pt_dist = get_double("manager.control_points_distance", -1.0);
    pp_.planning_horizon_ = get_double("manager.planning_horizon", 5.0);
    if (!node->has_parameter("manager.reference_path_tracking"))
      node->declare_parameter<bool>("manager.reference_path_tracking", true);
    reference_path_tracking_ = node->get_parameter("manager.reference_path_tracking").as_bool();
    if (!std::isfinite(pp_.max_vel_) || pp_.max_vel_ <= 0.0 ||
        !std::isfinite(pp_.max_acc_) || pp_.max_acc_ <= 0.0 ||
        !std::isfinite(pp_.ctrl_pt_dist) || pp_.ctrl_pt_dist <= 1e-6 ||
        !std::isfinite(pp_.planning_horizon_) || pp_.planning_horizon_ <= 0.0)
      throw std::invalid_argument("manager velocity, acceleration, control point distance and horizon must be finite and positive");
    RCLCPP_INFO(node_->get_logger(),
                "Mode3 reference_path_tracking=%s (read at startup); "
                "manager horizon=%.2f m, max_vel=%.2f m/s, max_acc=%.2f m/s^2",
                reference_path_tracking_ ? "true" : "false",
                pp_.planning_horizon_, pp_.max_vel_, pp_.max_acc_);

    local_data_.traj_id_ = 0;
    grid_map_.reset(new GridMap);
    grid_map_->initMap(node_);

    bspline_optimizer_rebound_.reset(new BsplineOptimizer);
    bspline_optimizer_rebound_->setParam(node_);
    bspline_optimizer_rebound_->setEnvironment(grid_map_);
    bspline_optimizer_rebound_->a_star_.reset(new AStar);
    bspline_optimizer_rebound_->a_star_->initGridMap(grid_map_, Eigen::Vector3i(100, 100, 100));

    visualization_ = vis;
  }

  // !SECTION

  void SCANPlannerManager::setLocalReferencePath(const std::vector<Eigen::Vector3d> &path)
  {
    local_reference_path_ = reference_path_tracking_ ? path : std::vector<Eigen::Vector3d>{};
  }

  // SECTION rebond replanning

  bool SCANPlannerManager::reboundReplan(Eigen::Vector3d start_pt, Eigen::Vector3d start_vel,
                                        Eigen::Vector3d start_acc, Eigen::Vector3d local_target_pt,
                                        Eigen::Vector3d local_target_vel, bool flag_polyInit, bool flag_randomPolyTraj)
  {

    static int count = 0;
    std::cout << endl
              << "[rebo replan]: -------------------------------------" << count++ << std::endl;
    cout.precision(3);
    cout << "start: " << start_pt.transpose() << ", " << start_vel.transpose() << "\ngoal:" << local_target_pt.transpose() << ", " << local_target_vel.transpose()
         << endl;

    if (!start_pt.allFinite() || !start_vel.allFinite() || !start_acc.allFinite() ||
        !local_target_pt.allFinite() || !local_target_vel.allFinite())
    {
      RCLCPP_ERROR(node_->get_logger(), "Rejecting non-finite local planning state");
      continuous_failures_count_++;
      return false;
    }
    if ((start_pt - local_target_pt).norm() < 0.2)
    {
      cout << "Close to goal" << endl;
      continuous_failures_count_++;
      return false;
    }

    auto t_start = std::chrono::steady_clock::now();
    double t_init = 0.0, t_opt = 0.0, t_refine = 0.0;

    /*** STEP 1: INIT ***/
    double ts = (start_pt - local_target_pt).norm() > 0.1 ? pp_.ctrl_pt_dist / pp_.max_vel_ * 1.2 : pp_.ctrl_pt_dist / pp_.max_vel_ * 5; // pp_.ctrl_pt_dist / pp_.max_vel_ is too tense, and will surely exceed the acc/vel limits
    vector<Eigen::Vector3d> point_set, start_end_derivatives;
    // 是否开启全局贴合
    const bool use_reference = reference_path_tracking_ && local_reference_path_.size() >= 2;
    bspline_optimizer_rebound_->setReferencePath(use_reference ? local_reference_path_ : std::vector<Eigen::Vector3d>{});
    static bool flag_first_call = true, flag_force_polynomial = false;
    bool flag_regenerate = false;
    do
    {
      point_set.clear();
      start_end_derivatives.clear();
      flag_regenerate = false;

      // 开全局贴合时的分支
      if (use_reference && !flag_randomPolyTraj)
      {
        // Seed from the entire reference segment, retaining its bends rather than joining only endpoints.
        auto route = local_reference_path_;
        route.front() = start_pt;
        route.back() = local_target_pt;
        double length = 0.0;
        for (size_t i = 1; i < route.size(); ++i)
          length += (route[i] - route[i - 1]).norm();
        if (!std::isfinite(length) || length / pp_.ctrl_pt_dist > kMaxInitializationPoints - 2)
        {
          RCLCPP_WARN(node_->get_logger(), "Reference initialization exceeds the sample limit");
          continuous_failures_count_++;
          return false;
        }
        const int segments = std::max(6, static_cast<int>(std::ceil(length / pp_.ctrl_pt_dist)));
        const double duration = std::max(1.5 * length / pp_.max_vel_,
                                         2.0 * std::sqrt(length / pp_.max_acc_));
        ts = duration / segments;
        point_set = resampleReferencePath(route, segments + 1);
        start_end_derivatives = {start_vel, local_target_vel, start_acc, Eigen::Vector3d::Zero()};
        flag_first_call = false;
        flag_force_polynomial = false;
      }
      else if (flag_first_call || flag_polyInit || flag_force_polynomial /*|| ( start_pt - local_target_pt ).norm() < 1.0*/) // Initial path generated from a min-snap traj by order.
      {
        flag_first_call = false;
        flag_force_polynomial = false;

        PolynomialTraj gl_traj;

        double dist = (start_pt - local_target_pt).norm();
        // Rest-to-rest triangular profile includes both acceleration and braking.
        // Omitting 2 here halves short-segment duration and creates a discontinuity at v^2/a.
        const double switching_distance = pp_.max_vel_ * pp_.max_vel_ / pp_.max_acc_;
        const double time = dist < switching_distance
            ? 2.0 * std::sqrt(dist / pp_.max_acc_)
            : (dist - switching_distance) / pp_.max_vel_ + 2.0 * pp_.max_vel_ / pp_.max_acc_;

        // 第一次初始化时使用两点进行多项式
        if (!flag_randomPolyTraj)
        {
          gl_traj = PolynomialTraj::one_segment_traj_gen(start_pt, start_vel, start_acc, local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), time);
        }
        else // 此外使用三个点进行多项式初始化
        {
          RCLCPP_INFO(node_->get_logger(), "开始尝试中点随机点");
          // 做插值
          // Ground-robot fallback perturbs XY only. Height is supplied by terrain/reference.
          const Eigen::Vector3d random_inserted_pt = groundRandomMidpoint(
              start_pt, local_target_pt, static_cast<double>(rand()) / RAND_MAX - 0.5,
              continuous_failures_count_);
          Eigen::MatrixXd pos(3, 3);
          pos.col(0) = start_pt;
          pos.col(1) = random_inserted_pt;
          pos.col(2) = local_target_pt;
          Eigen::VectorXd t(2);
          t(0) = t(1) = time / 2;
          gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, local_target_vel, start_acc, Eigen::Vector3d::Zero(), t);
        }

        double t = 0.0;
        bool sampled = false;
        ts *= 1.5;
        for (int attempt = 0; attempt < 16 && rclcpp::ok(); ++attempt)
        {
          ts /= 1.5;
          point_set.clear();
          if (!std::isfinite(time) || time <= 0.0 || !std::isfinite(ts) || ts <= 1e-6 ||
              std::ceil(time / ts) > kMaxInitializationPoints)
            break;
          bool too_far = false;
          Eigen::Vector3d last_pt = gl_traj.evaluate(0);
          const int count = static_cast<int>(std::ceil(time / ts));
          for (int i = 0; i < count; ++i)
          {
            t = i * ts;
            const Eigen::Vector3d pt = gl_traj.evaluate(t);
            if (!pt.allFinite()) break;
            if ((last_pt - pt).norm() > pp_.ctrl_pt_dist * 1.5)
            {
              too_far = true;
              break;
            }
            point_set.push_back(pt);
            last_pt = pt;
          }
          if (!too_far && point_set.size() == static_cast<size_t>(count) && point_set.size() >= 7)
          {
            sampled = true;
            break;
          }
        }
        if (!sampled)
        {
          RCLCPP_WARN(node_->get_logger(), "Polynomial initialization failed within the sampling budget");
          continuous_failures_count_++;
          return false;
        }
        start_end_derivatives = {gl_traj.evaluateVel(0), local_target_vel,
                                 gl_traj.evaluateAcc(0), gl_traj.evaluateAcc(t)};
      }

      else // Initial path generated from previous trajectory.
      {
        const double t_cur = (node_->now() - local_data_.start_time_).seconds();
        // Failed replans can consume the entire old trajectory. Never index an empty tail.
        if (!std::isfinite(t_cur) || !std::isfinite(local_data_.duration_) ||
            t_cur < 0.0 || t_cur >= local_data_.duration_ ||
            std::ceil((local_data_.duration_ - t_cur) / ts) + 1 > kMaxInitializationPoints)
        {
          RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                              "Old local trajectory is expired or too long; using polynomial initialization");
          flag_force_polynomial = true;
          flag_regenerate = true;
          continue;
        }

        std::vector<Eigen::Vector3d> segment_point;
        const int count = static_cast<int>(std::ceil((local_data_.duration_ - t_cur) / ts));
        for (int i = 0; i <= count; ++i)
          segment_point.push_back(local_data_.position_traj_.evaluateDeBoorT(
              std::min(t_cur + i * ts, local_data_.duration_)));

        const double tail_t = local_data_.duration_;
        const double poly_time = (segment_point.back() - local_target_pt).norm() / pp_.max_vel_ * 2;
        if (!std::isfinite(poly_time) || std::ceil(poly_time / ts) + segment_point.size() + 1 > kMaxInitializationPoints)
        {
          flag_force_polynomial = true;
          flag_regenerate = true;
          continue;
        }
        if (poly_time > ts)
        {
          auto bridge = PolynomialTraj::one_segment_traj_gen(
              segment_point.back(), local_data_.velocity_traj_.evaluateDeBoorT(tail_t),
              local_data_.acceleration_traj_.evaluateDeBoorT(tail_t),
              local_target_pt, local_target_vel, Eigen::Vector3d::Zero(), poly_time);
          for (int i = 1; i * ts < poly_time; ++i)
            segment_point.push_back(bridge.evaluate(i * ts));
        }
        segment_point.push_back(local_target_pt);
        std::string sample_error;
        if (!sampleInitialPolyline(segment_point, pp_.ctrl_pt_dist, point_set, sample_error))
        {
          RCLCPP_WARN(node_->get_logger(), "Unable to reuse trajectory: %s", sample_error.c_str());
          flag_force_polynomial = true;
          flag_regenerate = true;
          continue;
        }
        start_end_derivatives = {local_data_.velocity_traj_.evaluateDeBoorT(t_cur), local_target_vel,
                                 local_data_.acceleration_traj_.evaluateDeBoorT(t_cur), Eigen::Vector3d::Zero()};
        if (point_set.size() > pp_.planning_horizon_ / pp_.ctrl_pt_dist * 3)
        {
          flag_force_polynomial = true;
          flag_regenerate = true;
        }
      }
    } while (flag_regenerate);

    if (terrain_following_)
    {
      int out_of_grid = 0;
      if (!applyTerrainZReference(point_set, start_pt(2), local_target_pt(2), out_of_grid))
      {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                             "Rejecting trajectory: %d of %zu initial points are outside the "
                             "known ground grid; unknown ground is not treated as drivable",
                             out_of_grid, point_set.size());
        continuous_failures_count_++;
        return false;
      }
    }
    else if (use_reference)
    {
      // Preserve Mode3's supplied height profile, including during the random fallback attempt.
      const auto reference = resampleReferencePath(local_reference_path_, point_set.size());
      for (size_t i = 0; i < point_set.size(); ++i)
        point_set[i].z() = reference[i].z();
      point_set.front().z() = start_pt.z();
      point_set.back().z() = local_target_pt.z();
    }
    else
    {
      applyLinearZReference(point_set, start_pt(2), local_target_pt(2));
    }

    // 进行B样条初始化
    Eigen::MatrixXd ctrl_pts;
    UniformBspline::parameterizeToBspline(ts, point_set, start_end_derivatives, ctrl_pts);

    // 这里进行障碍检查和得多绕障的轨迹
    if (ctrl_pts.cols() < 7 || !ctrl_pts.allFinite())
    {
      RCLCPP_ERROR(node_->get_logger(), "Invalid control points after initialization");
      continuous_failures_count_++;
      return false;
    }
    vector<vector<Eigen::Vector3d>> a_star_paths;
    a_star_paths = bspline_optimizer_rebound_->initControlPoints(ctrl_pts, true);

    t_init = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();

    static int vis_id = 0;
    visualization_->displayInitPathList(point_set, 0.2, 0);
    visualization_->displayAStarList(a_star_paths, vis_id);

    t_start = std::chrono::steady_clock::now();

    /*** STEP 2: OPTIMIZE ***/
    bool flag_step_1_success = bspline_optimizer_rebound_->BsplineOptimizeTrajRebound(ctrl_pts, ts);
    cout << "first_optimize_step_success=" << flag_step_1_success << endl;
    if (!flag_step_1_success)
    {
      // visualization_->displayOptimalList( ctrl_pts, vis_id );
      continuous_failures_count_++;
      return false;
    }
    //visualization_->displayOptimalList( ctrl_pts, vis_id );

    // 优化改了 XY：按新的位置重新查询地形，并拒绝越界轨迹。
    if (!applyTerrainZToControlPoints(ctrl_pts, "optimized"))
    {
      continuous_failures_count_++;
      return false;
    }

    t_opt = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();
    t_start = std::chrono::steady_clock::now();

    /*** STEP 3: REFINE(RE-ALLOCATE TIME) IF NECESSARY ***/
    UniformBspline pos = UniformBspline(ctrl_pts, 3, ts);
    pos.setPhysicalLimits(pp_.max_vel_, pp_.max_acc_, pp_.feasibility_tolerance_);

    double ratio;
    bool flag_step_2_success = true;
    if (!pos.checkFeasibility(ratio, false))
    {
      RCLCPP_INFO(node_->get_logger(),
                  "Need to reallocate time: ratio=%.3f, dt=%.3f, start_speed=%.3f, target_distance=%.3f",
                  ratio, ts, start_vel.norm(), (local_target_pt - start_pt).norm());

      Eigen::MatrixXd optimal_control_points;
      flag_step_2_success = refineTrajAlgo(pos, start_end_derivatives, ratio, ts, optimal_control_points);
      if (flag_step_2_success)
      {
        // 时间重分配也会改变控制点位置，必须再按地形修正一次。
        if (!applyTerrainZToControlPoints(optimal_control_points, "refined"))
        {
          continuous_failures_count_++;
          return false;
        }
        pos = UniformBspline(optimal_control_points, 3, ts);
      }
    }

    if (!flag_step_2_success || !checkDynamicFeasibility(pos))
    {
      printf("\033[34mThis refined trajectory is unsafe or dynamically infeasible. Skip publishing it.\n\033[0m");
      continuous_failures_count_++;
      return false;
    }

    t_refine = std::chrono::duration<double>(std::chrono::steady_clock::now() - t_start).count();

    // save planned results
    updateTrajInfo(pos, node_->now());

    cout << "total time:\033[42m" << (t_init + t_opt + t_refine)
         << "\033[0m,optimize:" << (t_init + t_opt) << ",refine:" << t_refine << endl;

    // success. YoY
    continuous_failures_count_ = 0;
    return true;
  }

  bool SCANPlannerManager::EmergencyStop(Eigen::Vector3d stop_pos)
  {
    Eigen::MatrixXd control_points(3, 6);
    for (int i = 0; i < 6; i++)
    {
      control_points.col(i) = stop_pos;
    }

    updateTrajInfo(UniformBspline(control_points, 3, 1.0), node_->now());

    return true;
  }

  bool SCANPlannerManager::planGlobalTrajWaypoints(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                                  const std::vector<Eigen::Vector3d> &waypoints, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
  {

    // generate global reference trajectory

    if (waypoints.empty())
      return false;

    vector<Eigen::Vector3d> points;
    points.push_back(start_pos);

    for (size_t wp_i = 0; wp_i < waypoints.size(); wp_i++)
    {
      points.push_back(waypoints[wp_i]);
    }

    double total_len = 0;
    for (size_t i = 0; i < points.size() - 1; i++)
    {
      total_len += (points[i + 1] - points[i]).norm();
    }

    // insert intermediate points if too far
    // 如果两个点之间差距过大，会进行插值，但是目前用不到
    vector<Eigen::Vector3d> inter_points;
    double dist_thresh = max(total_len / 8, 4.0);

    for (size_t i = 0; i < points.size() - 1; ++i)
    {
      inter_points.push_back(points.at(i));
      double dist = (points.at(i + 1) - points.at(i)).norm();

      if (dist > dist_thresh)
      {
        int id_num = floor(dist / dist_thresh) + 1;

        for (int j = 1; j < id_num; ++j)
        {
          Eigen::Vector3d inter_pt =
              points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
          inter_points.push_back(inter_pt);
        }
      }
    }

    inter_points.push_back(points.back());

    // for ( int i=0; i<inter_points.size(); i++ )
    // {
    //   cout << inter_points[i].transpose() << endl;
    // }

    // write position matrix
    // 给每两个waypoints之间的路径分配时间，首段时间和尾端时间翻倍
    int pt_num = inter_points.size();
    Eigen::MatrixXd pos(3, pt_num);
    for (int i = 0; i < pt_num; ++i)
      pos.col(i) = inter_points[i];

    Eigen::Vector3d zero(0, 0, 0);
    Eigen::VectorXd time(pt_num - 1);
    for (int i = 0; i < pt_num - 1; ++i)
    {
      time(i) = (pos.col(i + 1) - pos.col(i)).norm() / (pp_.max_vel_);
    }

    time(0) *= 2.0;
    time(time.rows() - 1) *= 2.0;

    // 根据时间要求以及速度、加速度要求生成全局多项式轨迹供参考
    PolynomialTraj gl_traj;
    if (pos.cols() >= 3)
      gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, end_vel, start_acc, end_acc, time);
    else if (pos.cols() == 2)
      gl_traj = PolynomialTraj::one_segment_traj_gen(start_pos, start_vel, start_acc, pos.col(1), end_vel, end_acc, time(0));
    else
      return false;

    // 创建一个对象对全局轨迹进行管理
    auto time_now = node_->now();
    global_data_.setGlobalTraj(gl_traj, time_now);

    return true;
  }

  bool SCANPlannerManager::planGlobalTraj(const Eigen::Vector3d &start_pos, const Eigen::Vector3d &start_vel, const Eigen::Vector3d &start_acc,
                                         const Eigen::Vector3d &end_pos, const Eigen::Vector3d &end_vel, const Eigen::Vector3d &end_acc)
  {

    // generate global reference trajectory

    vector<Eigen::Vector3d> points;
    points.push_back(start_pos);
    points.push_back(end_pos);

    // insert intermediate points if too far
    vector<Eigen::Vector3d> inter_points;
    const double dist_thresh = 4.0;

    for (size_t i = 0; i < points.size() - 1; ++i)
    {
      inter_points.push_back(points.at(i));
      double dist = (points.at(i + 1) - points.at(i)).norm();

      if (dist > dist_thresh)
      {
        int id_num = floor(dist / dist_thresh) + 1;

        for (int j = 1; j < id_num; ++j)
        {
          Eigen::Vector3d inter_pt =
              points.at(i) * (1.0 - double(j) / id_num) + points.at(i + 1) * double(j) / id_num;
          inter_points.push_back(inter_pt);
        }
      }
    }

    inter_points.push_back(points.back());

    // write position matrix
    int pt_num = inter_points.size();
    Eigen::MatrixXd pos(3, pt_num);
    for (int i = 0; i < pt_num; ++i)
      pos.col(i) = inter_points[i];

    Eigen::Vector3d zero(0, 0, 0);
    Eigen::VectorXd time(pt_num - 1);
    for (int i = 0; i < pt_num - 1; ++i)
    {
      time(i) = (pos.col(i + 1) - pos.col(i)).norm() / (pp_.max_vel_);
    }

    time(0) *= 2.0;
    time(time.rows() - 1) *= 2.0;

    PolynomialTraj gl_traj;
    if (pos.cols() >= 3)
      gl_traj = PolynomialTraj::minSnapTraj(pos, start_vel, end_vel, start_acc, end_acc, time);
    else if (pos.cols() == 2)
      gl_traj = PolynomialTraj::one_segment_traj_gen(start_pos, start_vel, start_acc, end_pos, end_vel, end_acc, time(0));
    else
      return false;

    auto time_now = node_->now();
    global_data_.setGlobalTraj(gl_traj, time_now);

    return true;
  }

  bool SCANPlannerManager::refineTrajAlgo(UniformBspline &traj, vector<Eigen::Vector3d> &start_end_derivative, double ratio, double &ts, Eigen::MatrixXd &optimal_control_points)
  {
    double t_inc;

    Eigen::MatrixXd ctrl_pts; // = traj.getControlPoint()

    // std::cout << "ratio: " << ratio << std::endl;
    reparamBspline(traj, start_end_derivative, ratio, ctrl_pts, ts, t_inc);

    traj = UniformBspline(ctrl_pts, 3, ts);

    double t_step = traj.getTimeSum() / (ctrl_pts.cols() - 3);
    bspline_optimizer_rebound_->ref_pts_.clear();
    for (double t = 0; t < traj.getTimeSum() + 1e-4; t += t_step)
      bspline_optimizer_rebound_->ref_pts_.push_back(traj.evaluateDeBoorT(t));

    bool success = bspline_optimizer_rebound_->BsplineOptimizeTrajRefine(ctrl_pts, ts, optimal_control_points);

    return success;
  }

  void SCANPlannerManager::updateTrajInfo(const UniformBspline &position_traj, const rclcpp::Time time_now)
  {
    local_data_.start_time_ = time_now;
    local_data_.position_traj_ = position_traj;
    local_data_.velocity_traj_ = local_data_.position_traj_.getDerivative();
    local_data_.acceleration_traj_ = local_data_.velocity_traj_.getDerivative();
    local_data_.start_pos_ = local_data_.position_traj_.evaluateDeBoorT(0.0);
    local_data_.duration_ = local_data_.position_traj_.getTimeSum();
    local_data_.traj_id_ += 1;
  }

  bool SCANPlannerManager::checkDynamicFeasibility(UniformBspline position_traj)
  {
    UniformBspline vel_traj = position_traj.getDerivative();
    UniformBspline acc_traj = vel_traj.getDerivative();
    const double duration = position_traj.getTimeSum();
    const double sample_dt = std::max(0.01, std::min(0.05, duration / 50.0));
    const double vel_limit = pp_.max_vel_ + pp_.vel_tolerance_;
    const double acc_limit = pp_.max_acc_ + pp_.acc_tolerance_;

    for (double t = 0.0; t < duration + 1e-6; t += sample_dt)
    {
      const double tc = std::min(t, duration);
      Eigen::Vector3d vel = vel_traj.evaluateDeBoorT(tc);
      if (vel.norm() > vel_limit)
      {
        RCLCPP_WARN(node_->get_logger(),
                    "Dynamic feasibility failed: velocity at t=%.3f is %.3f > %.3f",
                    tc, vel.norm(), vel_limit);
        return false;
      }

      Eigen::Vector3d acc = acc_traj.evaluateDeBoorT(tc);
      if (acc.norm() > acc_limit)
      {
        RCLCPP_WARN(node_->get_logger(),
                    "Dynamic feasibility failed: acceleration at t=%.3f is %.3f > %.3f",
                    tc, acc.norm(), acc_limit);
        return false;
      }
    }

    return true;
  }

  void SCANPlannerManager::reparamBspline(UniformBspline &bspline, vector<Eigen::Vector3d> &start_end_derivative, double ratio,
                                         Eigen::MatrixXd &ctrl_pts, double &dt, double &time_inc)
  {
    double time_origin = bspline.getTimeSum();
    int seg_num = bspline.getControlPoint().cols() - 3;
    // double length = bspline.getLength(0.1);
    // int seg_num = ceil(length / pp_.ctrl_pt_dist);

    bspline.lengthenTime(ratio);
    double duration = bspline.getTimeSum();
    dt = duration / double(seg_num);
    time_inc = duration - time_origin;

    vector<Eigen::Vector3d> point_set;
    for (double time = 0.0; time <= duration + 1e-4; time += dt)
    {
      point_set.push_back(bspline.evaluateDeBoorT(time));
    }
    UniformBspline::parameterizeToBspline(dt, point_set, start_end_derivative, ctrl_pts);
  }

} // namespace scan_planner
