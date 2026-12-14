
#include <plan_manage/scan_replan_fsm.h>
#include <chrono>
#include <plan_manage/reference_path_utils.h>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace
{
  template <typename T>
  T load_parameter(rclcpp::Node *node, const std::string &name, const T &default_value)
  {
    if (!node->has_parameter(name)) node->declare_parameter<T>(name, default_value);
    return node->get_parameter(name).get_value<T>();
  }
} // namespace

namespace scan_planner
{

  void SCANReplanFSM::init(rclcpp::Node *node)
  {
    node_ = node;
    current_wp_ = 0;
    exec_state_ = FSM_EXEC_STATE::INIT;
    trigger_ = false;
    have_target_ = false;
    have_odom_ = false;
    rviz_height_ready_ = false;
    go2_execution_frozen_ = false;
    flag_escape_emergency_ = true;
    need_hover_stop_ = false;
    replan_fail_count_ = 0;
    last_freeze_update_time_ = node_->now();

    /*  fsm param  */
    navi_mode_ = load_parameter<int>(node_, "fsm.navi_mode", -1);
    waypoint_reached_distance_ = load_parameter<double>(node_, "fsm.waypoint_reached_distance", 0.5);
    if (!std::isfinite(waypoint_reached_distance_) || waypoint_reached_distance_ <= 0.0)
      throw std::runtime_error("fsm.waypoint_reached_distance must be finite and positive");
    finish_dist_ = load_parameter<double>(node_, "fsm.finish_dist", 0.15);
    finish_speed_ = load_parameter<double>(node_, "fsm.finish_speed", 0.1);
    handoff_distance_ = load_parameter<double>(node_, "fsm.handoff_distance", 0.15);
    handoff_velocity_ = load_parameter<double>(node_, "fsm.handoff_velocity", 0.25);
    for (const double limit : {finish_dist_, finish_speed_, handoff_distance_, handoff_velocity_})
      if (!std::isfinite(limit) || limit <= 0.0)
        throw std::runtime_error("Arrival and handoff limits must be finite and positive");
    replan_thresh_ = load_parameter<double>(node_, "fsm.thresh_replan", -1.0);
    no_replan_thresh_ = load_parameter<double>(node_, "fsm.thresh_no_replan", -1.0);
    planning_horizon_ = load_parameter<double>(node_, "fsm.planning_horizon", -1.0);
    emergency_time_ = load_parameter<double>(node_, "fsm.emergency_time", 1.0);
    enable_fail_safe_ = load_parameter<bool>(node_, "fsm.fail_safe", true);
    max_replan_fail_count_ = load_parameter<int>(node_, "fsm.max_replan_fail_count", 1000);
    recovery_path_max_age_ = load_parameter<double>(node_, "fsm.recovery_path_max_age", 1.0);
    recovery_odom_timeout_ = load_parameter<double>(node_, "fsm.recovery_odom_timeout", 0.5);
    if (max_replan_fail_count_ < 1 || !std::isfinite(recovery_path_max_age_) ||
        recovery_path_max_age_ <= 0.0 || !std::isfinite(recovery_odom_timeout_) || recovery_odom_timeout_ <= 0.0)
      throw std::runtime_error("Failure limit and recovery freshness limits must be positive");
    recovery_gate_.seed(static_cast<uint64_t>(std::chrono::system_clock::now().time_since_epoch().count()));
    self_inflation_z_up_ = load_parameter<double>(node_, "grid_map.obstacles_inflation_z_up", 0.0);
    self_inflation_z_down_ = load_parameter<double>(node_, "grid_map.obstacles_inflation_z_down", 0.0);
    self_double_cylinder_radius_ = load_parameter<double>(node_, "grid_map.double_cylinder_radius", 0.0);
    self_safety_margin_ = load_parameter<double>(node_, "grid_map.safety_margin", 0.0);
    self_double_cylinder_offset_ = load_parameter<double>(node_, "grid_map.double_cylinder_offset", 0.0);
    body_height_ = load_parameter<double>(node_, "grid_map.body_height", 0.0);
    const std::string ground_grid_file =
        load_parameter<std::string>(node_, "grid_map.ground_grid_file", std::string(""));
    if (!ground_grid_file.empty())
    {
      if (!ground_map_.load(ground_grid_file))
        throw std::runtime_error("grid_map.ground_grid_file could not be loaded: " + ground_grid_file);
      terrain_following_ = true;
      RCLCPP_INFO(node_->get_logger(),
                  "Terrain following ENABLED from %s: ground z in [%.3f, %.3f] m, "
                  "body height %.3f m; Mode 1 goal height will follow the terrain",
                  ground_grid_file.c_str(), ground_map_.minHeight(), ground_map_.maxHeight(),
                  body_height_);
    }
    self_inflation_frame_id_ = load_parameter<std::string>(node_, "grid_map.frame_id", "world");

    if (navi_mode_ == NAVI_MODE::PRESET_TARGET)
    {
      const auto flat_waypoints = load_parameter<std::vector<double>>(node_, "fsm.waypoints", {});
      if (flat_waypoints.empty() || flat_waypoints.size() % 3 != 0)
        throw std::runtime_error("navi_mode=2 requires non-empty fsm.waypoints with x,y,z triples");
      waypoint_num_ = static_cast<int>(flat_waypoints.size() / 3);
      preset_waypoints_.resize(waypoint_num_);
      for (int i = 0; i < waypoint_num_; i++)
      {
        preset_waypoints_[i] = Eigen::Vector3d(flat_waypoints[3 * i], flat_waypoints[3 * i + 1],
                                               flat_waypoints[3 * i + 2]);
      }
    }

    /* initialize main modules */
    visualization_.reset(new PlanningVisualization(node_));
    planner_manager_.reset(new SCANPlannerManager);
    planner_manager_->initPlanModules(node_, visualization_);

    planner_heartbeat_pub_ = node_->create_publisher<std_msgs::msg::Bool>("planning/heartbeat", 10);

    /* callback */
    exec_timer_ = node_->create_wall_timer(std::chrono::milliseconds(10),
                                           std::bind(&SCANReplanFSM::execFSMCallback, this));
    safety_timer_ = node_->create_wall_timer(std::chrono::milliseconds(50),
                                             std::bind(&SCANReplanFSM::checkCollisionCallback, this));
    odom_sub_ = node_->create_subscription<nav_msgs::msg::Odometry>(
        "body_pose", rclcpp::SensorDataQoS(),
        std::bind(&SCANReplanFSM::odometryCallback, this, std::placeholders::_1));
    go2_execution_frozen_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "planning/go2_execution_frozen", 10,
        std::bind(&SCANReplanFSM::go2ExecutionFrozenCallback, this, std::placeholders::_1));
    // 取消是任务级操作：只清跟踪器的轨迹不足以停止任务，规划器仍会继续发布轨迹。
    // 因此 FSM 也订阅同一取消输入，取消目标并停止发布。
    reset_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
        "planning/reset", 10,
        std::bind(&SCANReplanFSM::resetCallback, this, std::placeholders::_1));
    task_active_pub_ = node_->create_publisher<scan_planner_msgs::msg::TaskAuthorization>(
        "planning/task_active", rclcpp::QoS(1).reliable().transient_local());
    publishTaskActive(false);
    status_sub_ = node_->create_subscription<Status>(
        "planning/execution_status", 5,
        std::bind(&SCANReplanFSM::statusCallback, this, std::placeholders::_1));
    recovery_status_pub_ = node_->create_publisher<scan_planner_msgs::msg::RecoveryStatus>(
        "task/recovery_status", rclcpp::QoS(1).reliable().transient_local());

    bspline_pub_ = node_->create_publisher<scan_planner_msgs::msg::Bspline>("planning/bspline", 10);
    data_disp_pub_ = node_->create_publisher<scan_planner_msgs::msg::DataDisp>("planning/data_display", 100);
    self_inflation_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>(
        "self_inflation", rclcpp::QoS(1).reliable().transient_local());

    if (navi_mode_ == NAVI_MODE::MANUAL_TARGET)
    {
      goal_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
          "move_base_simple/goal", 1,
          [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
            manualGoalCallback(msg, false);
          });
      goal_3d_sub_ = node_->create_subscription<geometry_msgs::msg::PoseStamped>(
          "goal_3d", 1,
          [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr msg) {
            manualGoalCallback(msg, true);
          });
    }
    else if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
      path_sub_ = node_->create_subscription<scan_planner_msgs::msg::ReferencePath>(
          "initial_path", 1, std::bind(&SCANReplanFSM::pathCallback, this, std::placeholders::_1));
    else if (navi_mode_ == NAVI_MODE::PRESET_TARGET)
      RCLCPP_INFO(node_->get_logger(), "Preset waypoint mode will start after the first odometry message");
    else
      throw std::runtime_error("fsm.navi_mode must be 1, 2, or 3");
  }

  void SCANReplanFSM::planGlobalTrajbyGivenWps()
  {
    std::vector<Eigen::Vector3d> wps = preset_waypoints_;

    for (size_t i = 0; i < wps.size(); i++)
    {
      visualization_->displayGoalPoint(wps[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);
    }

    active_waypoints_ = wps;
    current_wp_ = 0;
    trigger_ = true;
    init_pt_ = odom_pos_;

    if (planNextWaypoint())
    {
      changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory to first preset waypoint");
    }
  }

  void SCANReplanFSM::manualGoalCallback(
      const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg, bool use_message_height)
  {
    if (!msg)
      return;

    if (!rviz_height_ready_)
    {
      RCLCPP_WARN(node_->get_logger(), "Ignore manual goal before receiving initial body pose");
      return;
    }

    const auto &p = msg->pose.position;
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z))
    {
      RCLCPP_WARN(node_->get_logger(), "Ignore manual goal with non-finite coordinates");
      return;
    }

    // 三维入口必须已转换到规划系；RViz 入口保留既有高度与过滤语义。
    if (use_message_height && msg->header.frame_id != self_inflation_frame_id_)
    {
      RCLCPP_WARN(node_->get_logger(), "Ignore 3D goal in frame '%s'; expected '%s'",
                  msg->header.frame_id.c_str(), self_inflation_frame_id_.c_str());
      return;
    }
    if (!use_message_height && p.z < -0.1)
      return;

    if (reset_requested_) return;
    // A manual goal replaces the previous task even when its local plan fails.
    retireTrajectory();
    have_target_ = false;
    need_hover_stop_ = false;
    replan_fail_count_ = 0;
    changeFSMExecState(WAIT_TARGET, "MANUAL_REPLACE");
    trigger_ = true;
    init_pt_ = odom_pos_;

    bool success = false;
    end_pt_ << p.x, p.y, use_message_height ? p.z : rviz_goal_height_;
    if (!use_message_height && terrain_following_)
    {
      // 地面机器人不控制 z：目标高度取目标处地面 + 机体高度。
      const double goal_z = ground_map_.heightAt(end_pt_(0), end_pt_(1)) + body_height_;
      RCLCPP_INFO(node_->get_logger(),
                  "Terrain following: goal (%.2f, %.2f) ground z=%.3f -> goal z=%.3f "
                  "(replacing rviz_goal_height %.3f)",
                  end_pt_(0), end_pt_(1), goal_z - body_height_, goal_z, rviz_goal_height_);
      end_pt_(2) = goal_z;
    }
    if (atGoal() || (end_pt_ - odom_pos_).head<2>().norm() < 1e-6)
    {
      visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 0);
      if (atGoal()) finishGoal();
      else trigger_ = false;  // Already at the requested XY while moving. Keep the stop.
      return;
    }
    success = planner_manager_->planGlobalTraj(odom_pos_, odom_vel_, Eigen::Vector3d::Zero(), end_pt_, Eigen::Vector3d::Zero(), Eigen::Vector3d::Zero());

    if (success)
      success = adjustGlobalTargetIfOccupied();

    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, 0);

    if (success)
    {

      /*** display ***/
      constexpr double step_size_t = 0.1;
      int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
      vector<Eigen::Vector3d> gloabl_traj(i_end);
      for (int i = 0; i < i_end; i++)
      {
        gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
      }

      end_vel_.setZero();
      have_target_ = true;
      ++reference_version_;
      changeFSMExecState(GEN_NEW_TRAJ, "TRIG");

      // visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(1, 0, 0, 1), 0.3, 0);
      visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    }
    else
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory");
    }
  }

  bool SCANReplanFSM::planGlobalTrajByWaypoints(const std::vector<Eigen::Vector3d> &waypoints)
  {
    if (waypoints.size() < 2)
    {
      RCLCPP_WARN(node_->get_logger(), "Reference path requires at least two points");
      return false;
    }

    end_pt_ = waypoints.back();
    std::vector<Eigen::Vector3d> reference_waypoints(waypoints.begin() + 1, waypoints.end());

    bool success = planner_manager_->planGlobalTrajWaypoints(
        waypoints.front(),
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero(),
        reference_waypoints,
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero());

    if (!success)
    {
      RCLCPP_ERROR(node_->get_logger(), "Unable to generate global trajectory from waypoints");
      return false;
    }

    if (!adjustGlobalTargetIfOccupied())
      return false;

    // Publish only the current successfully-built reference. Old higher marker ids
    // otherwise survive forever when a new Path has fewer waypoints.
    visualization_->clearGoalPoints();
    for (size_t i = 0; i < waypoints.size(); ++i)
      visualization_->displayGoalPoint(waypoints[i], Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, i);

    // 可视化部分
    // 全局多项式轨迹：Rviz里面的青色轨迹，每隔0.1秒取一个点做显示
    constexpr double step_size_t = 0.1;
    int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
    std::vector<Eigen::Vector3d> gloabl_traj(i_end);
    for (int i = 0; i < i_end; i++)
    {
      gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
    }

    end_vel_.setZero();
    have_target_ = true;
    visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, static_cast<int>(waypoints.size()) - 1);

    return true;
  }

  bool SCANReplanFSM::planNextWaypoint()
  {
    if (current_wp_ < 0 || current_wp_ >= (int)active_waypoints_.size())
    {
      RCLCPP_WARN(node_->get_logger(), "[navi_mode=%d] No active waypoint to plan", navi_mode_);
      return false;
    }

    ++reference_version_;
    end_pt_ = active_waypoints_[current_wp_];
    setStartStateFromOdomOrCurrentTraj();

    bool success = planner_manager_->planGlobalTraj(
        start_pt_,
        start_vel_,
        start_acc_,
        end_pt_,
        Eigen::Vector3d::Zero(),
        Eigen::Vector3d::Zero());

    if (!success)
    {
      RCLCPP_ERROR(node_->get_logger(), "[navi_mode=%d] Unable to generate trajectory to waypoint %d",
                   navi_mode_, current_wp_ + 1);
      return false;
    }

    if (!adjustGlobalTargetIfOccupied())
      return false;

    constexpr double step_size_t = 0.1;
    int i_end = floor(planner_manager_->global_data_.global_duration_ / step_size_t);
    std::vector<Eigen::Vector3d> gloabl_traj(i_end);
    for (int i = 0; i < i_end; i++)
    {
      gloabl_traj[i] = planner_manager_->global_data_.global_traj_.evaluate(i * step_size_t);
    }

    end_vel_.setZero();
    have_target_ = true;
    visualization_->displayGlobalPathList(gloabl_traj, 0.1, 0);
    visualization_->displayGoalPoint(end_pt_, Eigen::Vector4d(0, 0.5, 0.5, 1), 0.3, current_wp_);
    RCLCPP_INFO(node_->get_logger(), "[navi_mode=%d] Planning to waypoint %d/%zu: [%.2f, %.2f, %.2f]",
                navi_mode_, current_wp_ + 1, active_waypoints_.size(), end_pt_(0), end_pt_(1), end_pt_(2));

    return true;
  }

  bool SCANReplanFSM::isWaypointSequenceMode() const
  {
    return navi_mode_ == NAVI_MODE::PRESET_TARGET;
  }

  bool SCANReplanFSM::adjustGlobalTargetIfOccupied()
  {
    auto map = planner_manager_->grid_map_;
    auto &global_data = planner_manager_->global_data_;
    const double duration = global_data.global_duration_;
    if (!map || duration < 1e-3)
      return true;

    constexpr double sample_dt = 0.05;
    const int sample_num = std::max(1, static_cast<int>(std::ceil(duration / sample_dt)));
    const Eigen::Vector3d final_pt = global_data.global_traj_.evaluate(duration);
    const Eigen::Vector3d final_prev = global_data.global_traj_.evaluate(duration * (sample_num - 1) / sample_num);
    const int final_occ = map->getInflateOccupancy(final_pt, estimateYawFromSegment(final_prev, final_pt));
    if (final_occ <= 0)
      return true;

    for (int i = sample_num; i >= 0; --i)
    {
      const double t = duration * i / sample_num;
      const double prev_t = duration * std::max(0, i - 1) / sample_num;
      const Eigen::Vector3d pt = global_data.global_traj_.evaluate(t);
      const Eigen::Vector3d prev_pt = global_data.global_traj_.evaluate(prev_t);

      if (map->getInflateOccupancy(pt, estimateYawFromSegment(prev_pt, pt)) == 0)
      {
        const Eigen::Vector3d raw_end = end_pt_;
        end_pt_ = pt;
        global_data.global_duration_ = t;
        global_data.last_progress_time_ = std::min(global_data.last_progress_time_, t);
        RCLCPP_WARN(node_->get_logger(),
                    "Target [%.2f, %.2f, %.2f] is occupied; using [%.2f, %.2f, %.2f]",
                    raw_end(0), raw_end(1), raw_end(2), end_pt_(0), end_pt_(1), end_pt_(2));
        return true;
      }
    }

    RCLCPP_ERROR(node_->get_logger(),
                 "Target is occupied and no collision-free point was found on the global trajectory");
    return false;
  }

  void SCANReplanFSM::pathCallback(const scan_planner_msgs::msg::ReferencePath::ConstSharedPtr &msg)
  {
    using Reference = scan_planner_msgs::msg::ReferencePath;
    if (reset_requested_ || !msg || msg->mission_id == 0 ||
        (msg->type != Reference::NORMAL && msg->type != Reference::RECOVERY) ||
        (msg->type == Reference::NORMAL && msg->recovery_id != 0) ||
        (msg->type == Reference::RECOVERY &&
         (msg->mission_id != mission_id_ || !recovery_gate_.matches(msg->recovery_id))))
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                          "Ignoring invalid or unmatched ReferencePath mission_id/type/recovery_id");
      return;
    }
    if (recovery_gate_.waiting() && msg->type == Reference::NORMAL)
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                          "Recovery stop is latched; NORMAL path cannot authorize execution");
      return;
    }
    if (msg->type == Reference::NORMAL &&
        (msg->mission_id < mission_id_ || (msg->mission_id == mission_id_ && !mission_open_)))
    {
      RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 2000,
                           "Ignoring superseded or closed mission %llu",
                           static_cast<unsigned long long>(msg->mission_id));
      return;
    }
    const auto &path = msg->path;
    if (!have_odom_ || path.header.frame_id != self_inflation_frame_id_ ||
        rclcpp::Time(path.header.stamp).seconds() <= 0.0 ||
        (rclcpp::Time(path.header.stamp) - node_->now()).seconds() > 0.05 ||
        (msg->type == Reference::NORMAL && rclcpp::Time(path.header.stamp) <= normal_paths_after_))
    {
      RCLCPP_WARN(node_->get_logger(), "Ignoring path: no odometry, stale task input, or invalid planning frame/stamp");
      return;
    }
    std::vector<Eigen::Vector3d> waypoints;
    std::string error;
    if (!prepareReferenceWaypoints(path, body_height_, 0.5, waypoints, &error))
    {
      RCLCPP_WARN(node_->get_logger(), "Ignoring path: %s", error.c_str());
      return;
    }
    if (msg->type == Reference::RECOVERY)
    {
      reference_path_ = msg;  // Only the matching candidate can plan while locked.
      recovery_waypoints_ = std::move(waypoints);
      recovery_path_stamp_ = rclcpp::Time(path.header.stamp);
      recovery_candidate_ready_ = true;
      RCLCPP_INFO(node_->get_logger(), "RECOVERY %llu buffered; execution remains locked until local validation",
                  static_cast<unsigned long long>(msg->recovery_id));
      return;
    }

    // A validated envelope for a new mission supersedes the old grant, even
    // when both destinations coincide or building the new reference fails.
    if (msg->mission_id != mission_id_)
    {
      retireTrajectory();
      reference_path_.reset();
      mission_id_ = msg->mission_id;
      mission_open_ = true;
      have_target_ = trigger_ = false;
      replan_fail_count_ = 0;
      if (exec_state_ != INIT && exec_state_ != EMERGENCY_STOP)
        changeFSMExecState(WAIT_TARGET, "MISSION_CHANGE");
      RCLCPP_INFO(node_->get_logger(), "New global mission_id=%llu",
                  static_cast<unsigned long long>(mission_id_));
    }
    normal_paths_after_ = rclcpp::Time(path.header.stamp);

    // Preserve the current plan if a refresh of this mission is unusable.
    const bool retain = have_target_;
    GlobalTrajData previous_global;
    if (retain) previous_global = planner_manager_->global_data_;
    const Eigen::Vector3d previous_end = retain ? end_pt_ : Eigen::Vector3d::Zero();
    const Eigen::Vector3d previous_velocity = retain ? end_vel_ : Eigen::Vector3d::Zero();
    if (!planGlobalTrajByWaypoints(waypoints))
    {
      if (retain) planner_manager_->global_data_ = previous_global;
      end_pt_ = previous_end;
      end_vel_ = previous_velocity;
      have_target_ = retain;
      RCLCPP_ERROR(node_->get_logger(), "Unable to build NORMAL reference for current mission");
      return;
    }
    ++reference_version_;
    reference_path_ = msg;
    mission_goal_ground_ = waypoints.back();
    mission_goal_ground_.z() -= body_height_;
    trigger_ = true;
    if (exec_state_ == WAIT_TARGET) changeFSMExecState(GEN_NEW_TRAJ, "TRIG");
    else if (exec_state_ == EXEC_TRAJ) changeFSMExecState(REPLAN_TRAJ, "TRIG");
    RCLCPP_INFO(node_->get_logger(), "NORMAL reference path accepted: mission_id=%llu reference_version=%llu",
                static_cast<unsigned long long>(mission_id_),
                static_cast<unsigned long long>(reference_version_));
  }

  void SCANReplanFSM::publishRecoveryStatus(uint8_t state, const std::string &reason)
  {
    scan_planner_msgs::msg::RecoveryStatus msg;
    msg.header.stamp = node_->now();
    msg.header.frame_id = self_inflation_frame_id_;
    msg.state = state;
    msg.mission_id = mission_id_;
    msg.recovery_id = recovery_gate_.id();
    msg.current_body_pose.position.x = odom_pos_.x();
    msg.current_body_pose.position.y = odom_pos_.y();
    msg.current_body_pose.position.z = odom_pos_.z();
    msg.current_body_pose.orientation.x = odom_orient_.x();
    msg.current_body_pose.orientation.y = odom_orient_.y();
    msg.current_body_pose.orientation.z = odom_orient_.z();
    msg.current_body_pose.orientation.w = odom_orient_.w();
    msg.goal_ground.x = mission_goal_ground_.x();
    msg.goal_ground.y = mission_goal_ground_.y();
    msg.goal_ground.z = mission_goal_ground_.z();
    msg.body_height = body_height_;
    msg.reason = reason;
    recovery_status_pub_->publish(msg);
  }

  void SCANReplanFSM::tryRecoveryCandidate()
  {
    if (!recovery_gate_.waiting() || !recovery_candidate_ready_) return;
    const double path_age = (node_->now() - recovery_path_stamp_).seconds();
    if (path_age < -0.05 || path_age > recovery_path_max_age_)
    {
      recovery_candidate_ready_ = false;
      RCLCPP_WARN(node_->get_logger(), "RECOVERY candidate expired while waiting; remaining stopped");
      return;
    }
    const auto standstill = [&]() {
      const double age = (node_->now() - last_odom_receive_time_).seconds();
      return have_odom_ && age >= 0.0 && age <= recovery_odom_timeout_ && odom_vel_.norm() < 0.1;
    };
    if (!standstill() || !planner_manager_->grid_map_->hasCloudData()) return;

    // Exactly one validation per received candidate; all attempted trajectories remain unpublished.
    recovery_candidate_ready_ = false;
    bool success = planGlobalTrajByWaypoints(recovery_waypoints_);
    if (success)
    {
      start_pt_ = odom_pos_;
      start_vel_ = odom_vel_;
      start_acc_.setZero();
      validating_recovery_ = true;
      success = callReboundReplan(true, false);
      if (!success) success = callReboundReplan(true, true);
      validating_recovery_ = false;
    }
    const double validated_path_age = (node_->now() - recovery_path_stamp_).seconds();
    if (!success || !standstill() || reset_requested_ ||
        validated_path_age < -0.05 || validated_path_age > recovery_path_max_age_)
    {
      have_target_ = false;
      trigger_ = false;
      RCLCPP_WARN(node_->get_logger(), "RECOVERY local validation failed; remaining locked for id=%llu",
                  static_cast<unsigned long long>(recovery_gate_.id()));
      return;
    }
    const auto id = recovery_gate_.id();
    if (!recovery_gate_.resolve(id)) return;
    mission_goal_ground_ = recovery_waypoints_.back();
    mission_goal_ground_.z() -= body_height_;
    recovery_waypoints_.clear();
    normal_paths_after_ = node_->now();  // Drop NORMAL messages queued before this recovery committed.
    need_hover_stop_ = false;
    have_target_ = true;
    trigger_ = true;
    replan_fail_count_ = 0;
    ++reference_version_;
    publishLocalTrajectory();
    changeFSMExecState(EXEC_TRAJ, "RECOVERY_VALIDATED");
    flag_escape_emergency_ = true;
    publishRecoveryStatus(scan_planner_msgs::msg::RecoveryStatus::RESUMED, "Local recovery trajectory validated");
  }

  void SCANReplanFSM::odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg)
  {
    last_odom_receive_time_ = node_->now();
    odom_pos_(0) = msg->pose.pose.position.x;
    odom_pos_(1) = msg->pose.pose.position.y;
    odom_pos_(2) = msg->pose.pose.position.z;

    if (navi_mode_ == NAVI_MODE::MANUAL_TARGET && !rviz_height_ready_)
    {
      rviz_goal_height_ = odom_pos_(2);
      rviz_height_ready_ = true;
      RCLCPP_INFO(node_->get_logger(), "Set RViz goal height from initial body_pose z: %.3f", rviz_goal_height_);
    }

    odom_vel_(0) = msg->twist.twist.linear.x;
    odom_vel_(1) = msg->twist.twist.linear.y;
    odom_vel_(2) = msg->twist.twist.linear.z;

    //odom_acc_ = estimateAcc( msg );

    odom_orient_.w() = msg->pose.pose.orientation.w;
    odom_orient_.x() = msg->pose.pose.orientation.x;
    odom_orient_.y() = msg->pose.pose.orientation.y;
    odom_orient_.z() = msg->pose.pose.orientation.z;

    have_odom_ = true;
    publishSelfInflationMarker();
    // Mode 2 自动起步：必须等到**已经有云输入**。否则第一帧 odom 就会在地图为空的
    // 情况下规划，局部轨迹的碰撞/可行性检查失去意义（影子接入实测：连续 dynamic
    // feasibility failed 999 次、没有任何轨迹；仿真里因为渲染几乎同时到达而侥幸不触发）。
    if (navi_mode_ == NAVI_MODE::PRESET_TARGET && !preset_started_
        && planner_manager_ && planner_manager_->grid_map_
        && planner_manager_->grid_map_->hasCloudData())
    {
      preset_started_ = true;
      planGlobalTrajbyGivenWps();
    }
  }

  void SCANReplanFSM::go2ExecutionFrozenCallback(const std_msgs::msg::Bool::ConstSharedPtr &msg)
  {
    go2_execution_frozen_ = msg->data;
  }

  void SCANReplanFSM::statusCallback(Status::ConstSharedPtr msg)
  {
    if (!task_active_ || msg->task_id != task_counter_ ||
        msg->traj_id != planner_manager_->local_data_.traj_id_) return;
    if (msg->state == Status::INTERRUPTED)
    {
      // A stale odometry stream or planner heartbeat must not restart the old task.
      reset_requested_ = true;
      return;
    }
    if (msg->reference_version == reference_version_) execution_state_ = msg->state;
  }

  bool SCANReplanFSM::atGoal() const
  {
    const double age = (node_->now() - last_odom_receive_time_).seconds();
    return have_odom_ && age >= 0.0 && age <= recovery_odom_timeout_ &&
           (end_pt_ - odom_pos_).head<2>().norm() < finish_dist_ &&
           odom_vel_.head<2>().norm() < finish_speed_;
  }

  void SCANReplanFSM::retireTrajectory()
  {
    if (task_active_) publishTaskActive(false);
    auto &info = planner_manager_->local_data_;
    info.start_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    info.duration_ = 0.0;
    execution_state_ = Status::TRACKING;
  }

  void SCANReplanFSM::finishGoal()
  {
    retireTrajectory();
    mission_open_ = false;
    reference_path_.reset();
    have_target_ = trigger_ = false;
    replan_fail_count_ = 0;
    active_waypoints_.clear();
    current_wp_ = 0;
    changeFSMExecState(WAIT_TARGET, "GOAL_REACHED");
  }

  void SCANReplanFSM::publishTaskActive(bool active)
  {
    // Revocation also advances the cutoff when an already-stopped task becomes latched.
    if (active)
      ++task_counter_;   // 新任务：编号自增，执行端据此拒绝延迟到达的旧授权
    task_active_ = active;
    scan_planner_msgs::msg::TaskAuthorization msg;
    msg.header.stamp = node_->now();
    msg.header.frame_id = self_inflation_frame_id_;
    msg.active = active;
    msg.task_id = task_counter_;
    task_active_pub_->publish(msg);
    RCLCPP_INFO(node_->get_logger(), "Task authorization: %s (task_id=%u)",
                active ? "GRANTED" : "REVOKED", task_counter_);
  }

  void SCANReplanFSM::resetCallback(const std_msgs::msg::Bool::ConstSharedPtr &msg)
  {
    // 只置标志，实际取消在 execFSMCallback 里做，保证与状态机在同一线程、同一时刻生效。
    if (msg->data)
      reset_requested_ = true;
  }

  void SCANReplanFSM::resetTask()
  {
    if (recovery_gate_.waiting())
      publishRecoveryStatus(scan_planner_msgs::msg::RecoveryStatus::CANCELLED, "Task reset");
    recovery_gate_.cancel();
    mission_open_ = false;
    reference_path_.reset();
    recovery_candidate_ready_ = false;
    recovery_waypoints_.clear();
    normal_paths_after_ = node_->now();
    // 取消任务：清除目标与已规划轨迹的时间基准，回到 WAIT_TARGET。
    // 之后 FSM 不再发布任何 Bspline，跟踪器也就没有可执行的东西。
    have_target_ = false;
    trigger_ = false;
    need_hover_stop_ = false;
    replan_fail_count_ = 0;
    end_pt_.setZero();
    end_vel_.setZero();
    active_waypoints_.clear();
    current_wp_ = 0;
    // Mode 2 的 waypoint 任务由 odometryCallback 在 preset_started_ 为 false 时自动起步；
    // 保持为 true，取消后不会自动重启（重新开始需要重启 launch）。
    preset_started_ = true;

    LocalTrajData *info = &planner_manager_->local_data_;
    info->start_time_ = rclcpp::Time(0, 0, RCL_ROS_TIME);
    info->duration_ = 0.0;
    info->traj_id_ = 0;
    planner_manager_->global_data_.global_duration_ = 0.0;

    publishTaskActive(false);
    changeFSMExecState(WAIT_TARGET, "RESET");
    RCLCPP_WARN(node_->get_logger(),
                "Task cancelled: target and planned trajectory cleared; "
                "waiting for a new goal before any further motion");
  }

  void SCANReplanFSM::updateLocalTrajTimeFreeze()
  {
    const rclcpp::Time now = node_->now();
    double dt = (now - last_freeze_update_time_).seconds();
    last_freeze_update_time_ = now;

    if (dt <= 0.0 || dt > 0.2)
      return;

    LocalTrajData *info = &planner_manager_->local_data_;
    if (go2_execution_frozen_ && info->start_time_.seconds() > 1e-5)
      info->start_time_ += rclcpp::Duration::from_seconds(dt);
  }

  double SCANReplanFSM::getOdomYaw() const
  {
    Eigen::Vector3d heading = odom_orient_.toRotationMatrix().col(0);
    if (heading.head<2>().squaredNorm() < 1e-8)
      return 0.0;
    return std::atan2(heading(1), heading(0));
  }

  double SCANReplanFSM::estimateYawFromSegment(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const
  {
    Eigen::Vector2d diff(to(0) - from(0), to(1) - from(1));
    if (diff.squaredNorm() < 1e-8)
      return getOdomYaw();
    return std::atan2(diff(1), diff(0));
  }

  void SCANReplanFSM::publishSelfInflationMarker()
  {
    const double radius = std::max(0.0, self_double_cylinder_radius_ + self_safety_margin_);
    const double z_up = std::max(0.0, self_inflation_z_up_);
    const double z_down = std::max(0.0, self_inflation_z_down_);
    const double height = std::max(1e-3, z_up + z_down);

    visualization_msgs::msg::Marker marker;
    marker.header.frame_id = self_inflation_frame_id_.empty() ? "world" : self_inflation_frame_id_;
    marker.header.stamp = node_->now();
    marker.ns = "self_inflation";
    marker.type = visualization_msgs::msg::Marker::CYLINDER;
    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.pose.orientation.w = 1.0;
    marker.scale.x = 2.0 * radius;
    marker.scale.y = 2.0 * radius;
    marker.scale.z = height;
    marker.color.r = 0.1;
    marker.color.g = 0.6;
    marker.color.b = 1.0;
    marker.color.a = 0.4;
    marker.lifetime = rclcpp::Duration::from_seconds(0.2);

    Eigen::Vector3d center = odom_pos_;
    center(2) += 0.5 * (z_up - z_down);

    Eigen::Vector3d heading(std::cos(getOdomYaw()), std::sin(getOdomYaw()), 0.0);
    Eigen::Vector3d front = center + self_double_cylinder_offset_ * heading;
    Eigen::Vector3d rear = center - self_double_cylinder_offset_ * heading;

    marker.id = 0;
    marker.pose.position.x = front(0);
    marker.pose.position.y = front(1);
    marker.pose.position.z = front(2);
    self_inflation_pub_->publish(marker);

    // 双圆柱退化（全向哨兵 offset=0）时前后两个圆柱完全重合，无需重复发布；
    // 改为补一个机头朝向箭头，使 RViz 同时显示"包络 + 实际车身朝向"。
    const bool degenerate = std::abs(self_double_cylinder_offset_) < 1e-9;
    if (!degenerate)
    {
      marker.id = 1;
      marker.pose.position.x = rear(0);
      marker.pose.position.y = rear(1);
      marker.pose.position.z = rear(2);
      self_inflation_pub_->publish(marker);
    }

    visualization_msgs::msg::Marker heading_marker;
    heading_marker.header = marker.header;
    heading_marker.ns = "self_heading";
    heading_marker.id = 2;
    heading_marker.type = visualization_msgs::msg::Marker::ARROW;
    heading_marker.action = visualization_msgs::msg::Marker::ADD;
    heading_marker.pose.position.x = odom_pos_(0);
    heading_marker.pose.position.y = odom_pos_(1);
    heading_marker.pose.position.z = center(2);
    const double yaw = getOdomYaw();
    heading_marker.pose.orientation.x = 0.0;
    heading_marker.pose.orientation.y = 0.0;
    heading_marker.pose.orientation.z = std::sin(0.5 * yaw);
    heading_marker.pose.orientation.w = std::cos(0.5 * yaw);
    heading_marker.scale.x = std::max(0.2, 2.0 * radius + 0.25);
    heading_marker.scale.y = 0.06;
    heading_marker.scale.z = 0.06;
    heading_marker.color.r = 1.0;
    heading_marker.color.g = 0.35;
    heading_marker.color.b = 0.0;
    heading_marker.color.a = 1.0;
    heading_marker.lifetime = rclcpp::Duration::from_seconds(0.2);
    self_inflation_pub_->publish(heading_marker);
  }

  void SCANReplanFSM::changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call)
  {
    if (new_state == EMERGENCY_STOP)
    {
      if (exec_state_ != EMERGENCY_STOP) flag_escape_emergency_ = true;
      publishTaskActive(false);
    }


    if (new_state == exec_state_)
      continuously_called_times_++;
    else
      continuously_called_times_ = 1;

    static string state_str[7] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP"};
    int pre_s = int(exec_state_);
    exec_state_ = new_state;
    cout << "[" + pos_call + "]: from " + state_str[pre_s] + " to " + state_str[int(new_state)] << endl;
  }

  std::pair<int, SCANReplanFSM::FSM_EXEC_STATE> SCANReplanFSM::timesOfConsecutiveStateCalls()
  {
    return std::pair<int, FSM_EXEC_STATE>(continuously_called_times_, exec_state_);
  }

  void SCANReplanFSM::printFSMExecState()
  {
    static string state_str[7] = {"INIT", "WAIT_TARGET", "GEN_NEW_TRAJ", "REPLAN_TRAJ", "EXEC_TRAJ", "EMERGENCY_STOP"};

    cout << "[FSM]: state: " + state_str[int(exec_state_)] << endl;
  }

  void SCANReplanFSM::execFSMCallback()
  {
    // Same executor as planning: a blocked planning callback also stops this heartbeat.
    std_msgs::msg::Bool heartbeat;
    heartbeat.data = true;
    planner_heartbeat_pub_->publish(heartbeat);
    updateLocalTrajTimeFreeze();

    if (reset_requested_)
    {
      reset_requested_ = false;
      resetTask();
      return;
    }

    static int fsm_num = 0;
    fsm_num++;
    if (fsm_num == 100)
    {
      printFSMExecState();
      if (!have_odom_)
        cout << "no odom." << endl;
      if (!trigger_)
        cout << "wait for goal." << endl;
      fsm_num = 0;
    }

    if (have_target_ && (exec_state_ == GEN_NEW_TRAJ || exec_state_ == REPLAN_TRAJ ||
                         exec_state_ == EXEC_TRAJ))
    {
      const bool intermediate = isWaypointSequenceMode() &&
          current_wp_ + 1 < static_cast<int>(active_waypoints_.size());
      if (intermediate && (node_->now() - last_odom_receive_time_).seconds() <= recovery_odom_timeout_ &&
          (end_pt_ - odom_pos_).head<2>().norm() < waypoint_reached_distance_)
      {
        ++current_wp_;
        if (!planNextWaypoint())
        {
          need_hover_stop_ = true;
          changeFSMExecState(EMERGENCY_STOP, "WAYPOINT_FAILED");
          return;
        }
        changeFSMExecState(GEN_NEW_TRAJ, "WAYPOINT_REACHED");
        return;
      }
      // A newly accepted goal may already be inside tolerance, with no
      // executable segment. During tracking require matching controller feedback.
      if (!intermediate && atGoal() &&
          (exec_state_ != EXEC_TRAJ || execution_state_ == Status::REACHED))
      {
        finishGoal();
        return;
      }
    }

    switch (exec_state_)
    {
    case INIT:
    {
      if (!have_odom_)
      {
        return;
      }
      if (!trigger_)
      {
        return;
      }
      changeFSMExecState(WAIT_TARGET, "FSM");
      break;
    }

    case WAIT_TARGET:
    {
      if (!have_target_)
        return;
      else
      {
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }
      break;
    }

    case GEN_NEW_TRAJ:
    {
      // 先尝试能否衔接上之前轨迹的速度以及加速度，以让运动平滑
      if (!task_active_)
      {
        start_pt_ = odom_pos_;
        start_vel_ = odom_vel_;
        start_acc_.setZero();
      }
      else setStartStateFromOdomOrCurrentTraj();

      // Eigen::Vector3d rot_x = odom_orient_.toRotationMatrix().block(0, 0, 3, 1);
      // start_yaw_(0)         = atan2(rot_x(1), rot_x(0));
      // start_yaw_(1) = start_yaw_(2) = 0.0;

      // 判断是不是第一次进入这个状态或者从别的状态重新切换到这个状态
      bool flag_random_poly_init;
      if (timesOfConsecutiveStateCalls().first == 1)
        flag_random_poly_init = false;
      else
        flag_random_poly_init = true;

      bool success = callReboundReplan(true, flag_random_poly_init);
      if (success)
      {

        replan_fail_count_ = 0;
        changeFSMExecState(EXEC_TRAJ, "FSM");
        flag_escape_emergency_ = true;
      }
      else
      {
        replan_fail_count_++;
        changeFSMExecState(GEN_NEW_TRAJ, "FSM");
      }
      break;
    }

    case REPLAN_TRAJ:
    {

      if (planFromCurrentTraj())
      {
        replan_fail_count_ = 0;
        changeFSMExecState(EXEC_TRAJ, "FSM");
      }
      else
      {
        replan_fail_count_++;
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }

      break;
    }

    case EXEC_TRAJ:
    {
      /* determine if need to replan */
      LocalTrajData *info = &planner_manager_->local_data_;
      rclcpp::Time time_now = node_->now();
      double t_cur = (time_now - info->start_time_).seconds();
      t_cur = min(info->duration_, t_cur);

      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t_cur);

      if (execution_state_ != Status::TRACKING || t_cur >= info->duration_)
      {
        // Never promote a waypoint or finish a task based on elapsed time.
        retireTrajectory();
        changeFSMExecState(GEN_NEW_TRAJ, "FRESH_START");
        return;
      }
      else if ((end_pt_ - pos).norm() < no_replan_thresh_)
      {
        // cout << "near end" << endl;
        return;
      }
      else if ((info->start_pos_ - pos).norm() < replan_thresh_)
      {
        // cout << "near start" << endl;
        return;
      }
      else
      {
        changeFSMExecState(REPLAN_TRAJ, "FSM");
      }
      break;
    }

    case EMERGENCY_STOP:
    {
      if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
      {
        if (flag_escape_emergency_)
        {
          // The controller already holds zero under revoked authorization. Do not queue a hold
          // spline that could arrive after the future recovery trajectory is authorized.
          planner_manager_->EmergencyStop(odom_pos_);
          flag_escape_emergency_ = false;
        }
        else if (recovery_gate_.waiting()) tryRecoveryCandidate();
        else if (have_target_ && enable_fail_safe_ && !need_hover_stop_ && odom_vel_.norm() < 0.1)
          changeFSMExecState(GEN_NEW_TRAJ, "TEMPORARY_STOP_RETRY");
        break;
      }

      if (!flag_escape_emergency_)
      {
        if (enable_fail_safe_ && !need_hover_stop_ && odom_vel_.norm() < 0.1)
          changeFSMExecState(GEN_NEW_TRAJ, "FSM");
        else if (enable_fail_safe_ && need_hover_stop_ && odom_vel_.norm() < 0.1)
        {
          RCLCPP_INFO(node_->get_logger(),
                      "Exiting EMERGENCY_STOP; switching to WAIT_TARGET for a new target");
          need_hover_stop_ = false;
          have_target_ = false;
          trigger_ = false;
          changeFSMExecState(WAIT_TARGET, "EMERGENCY_EXIT");
        }
      }

      flag_escape_emergency_ = false;
      break;
    }
    }

    finishProcess();

    data_disp_.header.stamp = node_->now();
    data_disp_pub_->publish(data_disp_);
  }

  void SCANReplanFSM::finishProcess()
  {
    if (replan_fail_count_ >= max_replan_fail_count_)
    {
      RCLCPP_WARN(node_->get_logger(),
                  "Replan failed %d times; emergency stop and wait for a new target", replan_fail_count_);
      replan_fail_count_ = 0;
      need_hover_stop_ = true;
      flag_escape_emergency_ = true;
      if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
      {
        if (!recovery_gate_.begin()) return;
        recovery_candidate_ready_ = false;
        recovery_waypoints_.clear();
        have_target_ = false;
        trigger_ = false;
      }
      changeFSMExecState(EMERGENCY_STOP, "finishProcess");
      if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
      {
        publishRecoveryStatus(scan_planner_msgs::msg::RecoveryStatus::REQUIRED, "Local replan failure limit reached");
        RCLCPP_WARN(node_->get_logger(), "Recovery stop latched, recovery_id=%llu",
                    static_cast<unsigned long long>(recovery_gate_.id()));
      }
    }
  }

  bool SCANReplanFSM::planFromCurrentTraj(bool allow_reuse)
  {
    LocalTrajData *info = &planner_manager_->local_data_;
    rclcpp::Time time_now = node_->now();
    double t_cur = (time_now - info->start_time_).seconds();
    const bool valid_time = t_cur >= 0.0 && t_cur < info->duration_;
    t_cur = std::clamp(t_cur, 0.0, info->duration_);

    if (navi_mode_ == NAVI_MODE::REFERENCE_PATH)
    {
      const Eigen::Vector3d ref_pos = info->position_traj_.evaluateDeBoorT(t_cur);
      const Eigen::Vector3d ref_vel = info->velocity_traj_.evaluateDeBoorT(t_cur);
      const bool continuous = task_active_ && execution_state_ == Status::TRACKING && valid_time &&
          (ref_pos - odom_pos_).head<2>().norm() <= handoff_distance_ &&
          (ref_vel - odom_vel_).head<2>().norm() <= handoff_velocity_;
      start_pt_ = continuous ? ref_pos : odom_pos_;
      start_vel_ = continuous ? ref_vel : odom_vel_;
      start_acc_.setZero();
      if (continuous) start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

      // Fresh initialization must also bypass reuse of the old spline tail.
      if (continuous && allow_reuse && !planner_manager_->referencePathTracking() &&
          callReboundReplan(false, false)) return true;
      return callReboundReplan(true, false) || callReboundReplan(true, true);
    }

    setStartStateFromOdomOrCurrentTraj();

    if (!planner_manager_->planGlobalTraj(
            start_pt_,
            start_vel_,
            start_acc_,
            end_pt_,
            Eigen::Vector3d::Zero(),
            Eigen::Vector3d::Zero()))
    {
      RCLCPP_ERROR(node_->get_logger(),
                   "[navi_mode=%d] Unable to refresh global trajectory from odom to current target", navi_mode_);
      return false;
    }

    if (!adjustGlobalTargetIfOccupied())
      return false;

    bool success = callReboundReplan(true, false);
    if (!success)
    {
      success = callReboundReplan(true, true);
      if (!success)
        return false;
    }

    return true;
  }

  void SCANReplanFSM::setStartStateFromOdomOrCurrentTraj()
  {
    // odom_pos_的更新速度根据odom发布的频率
    start_pt_ = odom_pos_;
    start_vel_ = odom_vel_;
    start_acc_.setZero();

    // 如果是第一次启动，会在这里返回
    LocalTrajData *info = &planner_manager_->local_data_;
    if (info->start_time_.seconds() < 1e-5 || info->duration_ <= 1e-5)
      return;

    // 旧轨迹已经到期时从实测状态开始。
    const double raw_t_cur = (node_->now() - info->start_time_).seconds();
    if (raw_t_cur < -1e-3 || raw_t_cur >= info->duration_)
      return;

    const double t_cur = std::min(std::max(raw_t_cur, 0.0), info->duration_);
    start_vel_ = info->velocity_traj_.evaluateDeBoorT(t_cur);
    start_acc_ = info->acceleration_traj_.evaluateDeBoorT(t_cur);

    // 如果衔接上之前的轨迹但是发现目标方向和上一段轨迹的速度方向成钝角，则回到0速度
    const Eigen::Vector2d to_goal = end_pt_.head<2>() - odom_pos_.head<2>();
    if (to_goal.norm() > 1e-3 && start_vel_.head<2>().dot(to_goal) < 0.0)
    {
      start_vel_.setZero();
      start_acc_.setZero();
    }
  }

  void SCANReplanFSM::checkCollisionCallback()
  {
    updateLocalTrajTimeFreeze();

    LocalTrajData *info = &planner_manager_->local_data_;
    auto map = planner_manager_->grid_map_;

    if (!task_active_ || reset_requested_ || execution_state_ != Status::TRACKING ||
        exec_state_ == WAIT_TARGET ||
        (navi_mode_ == NAVI_MODE::REFERENCE_PATH &&
         (recovery_gate_.waiting() || exec_state_ == EMERGENCY_STOP)) || info->start_time_.seconds() < 1e-5)
      return;

    /* ---------- check trajectory ---------- */
    constexpr double time_step = 0.01;
    double t_cur = (node_->now() - info->start_time_).seconds();
    double t_2_3 = info->duration_ * 2 / 3;
    for (double t = t_cur; t < info->duration_; t += time_step)
    {
      if (t_cur < t_2_3 && t >= t_2_3) // If t_cur < t_2_3, only the first 2/3 partition of the trajectory is considered valid and will get checked.
        break;

      Eigen::Vector3d pos = info->position_traj_.evaluateDeBoorT(t);
      Eigen::Vector3d pos_next = info->position_traj_.evaluateDeBoorT(std::min(t + time_step, info->duration_));
      if (map->getInflateOccupancy(pos, estimateYawFromSegment(pos, pos_next)))
      {
        if (planFromCurrentTraj(false)) // Do not seed from a known colliding trajectory.
        {
          changeFSMExecState(EXEC_TRAJ, "SAFETY");
          return;
        }
        else
        {
          if (t - t_cur < emergency_time_) // 0.8s of emergency time
          {
            RCLCPP_WARN(node_->get_logger(), "Obstacle discovered; emergency stop in %.3fs", t - t_cur);
            changeFSMExecState(EMERGENCY_STOP, "SAFETY");
          }
          else
          {
            //ROS_WARN("current traj in collision, replan.");
            changeFSMExecState(REPLAN_TRAJ, "SAFETY");
          }
          return;
        }
        break;
      }
    }
  }

  bool SCANReplanFSM::callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj)
  {
    if (recovery_gate_.waiting() && !validating_recovery_) return false;
    // 获得向前进行局部B样条优化的一个局部目标点
    getLocalTarget();

    const bool plan_success = planner_manager_->reboundReplan(
        start_pt_, start_vel_, start_acc_, local_target_pt_, local_target_vel_,
        flag_use_poly_init, flag_randomPolyTraj);

    cout << "final_plan_success=" << plan_success << endl;

    if (plan_success && !recovery_gate_.waiting()) publishLocalTrajectory();
    return plan_success;
  }

  void SCANReplanFSM::publishLocalTrajectory()
  {
      auto info = &planner_manager_->local_data_;

      // Only a validated local plan can create a new execution grant.
      if (!task_active_) publishTaskActive(true);
      execution_state_ = Status::TRACKING;
      scan_planner_msgs::msg::Bspline bspline;
      bspline.task_id = task_counter_;
      bspline.reference_version = reference_version_;
      const bool intermediate = isWaypointSequenceMode() &&
          current_wp_ + 1 < static_cast<int>(active_waypoints_.size());
      bspline.final_segment = !intermediate && (local_target_pt_ - end_pt_).head<2>().norm() < 1e-6;
      bspline.target.x = end_pt_.x();
      bspline.target.y = end_pt_.y();
      bspline.target.z = end_pt_.z();
      bspline.order = 3;
      bspline.start_time = info->start_time_;
      bspline.traj_id = info->traj_id_;

      Eigen::MatrixXd pos_pts = info->position_traj_.getControlPoint();
      bspline.pos_pts.reserve(pos_pts.cols());
      for (int i = 0; i < pos_pts.cols(); ++i)
      {
        geometry_msgs::msg::Point pt;
        pt.x = pos_pts(0, i);
        pt.y = pos_pts(1, i);
        pt.z = pos_pts(2, i);
        bspline.pos_pts.push_back(pt);
      }

      Eigen::VectorXd knots = info->position_traj_.getKnot();
      bspline.knots.reserve(knots.rows());
      for (int i = 0; i < knots.rows(); ++i)
      {
        bspline.knots.push_back(knots(i));
      }

      bspline_pub_->publish(bspline);

      visualization_->displayOptimalTraj(info->position_traj_, 0);
  }

  void SCANReplanFSM::getLocalTarget()
  {
    const double max_vel = planner_manager_->pp_.max_vel_;
    const double max_acc = planner_manager_->pp_.max_acc_;
    const double braking_distance = max_vel * max_vel / (2.0 * max_acc);
    if (navi_mode_ == NAVI_MODE::REFERENCE_PATH && reference_path_ &&
        !planner_manager_->referencePathTracking())
    {
      // Keep the existing occupied-goal truncation and occupied-target search.
      const auto &path = reference_path_->path;
      const auto &end = path.poses.back().pose.position;
      const auto is_free = [&](const Eigen::Vector3d &pt) {
        return planner_manager_->grid_map_->getInflateOccupancy(
            pt, estimateYawFromSegment(odom_pos_, pt)) == 0;
      };
      PathPreview preview;
      if ((end_pt_ - Eigen::Vector3d(end.x, end.y, end.z + body_height_)).norm() < 1e-6 &&
          previewReference(path, body_height_, odom_pos_, planning_horizon_, preview) &&
          is_free(preview.position))
      {
        local_target_pt_ = preview.position;
        local_target_vel_.setZero();
        if (preview.remaining >= braking_distance)
        {
          // At rest the velocity has no reliable incoming direction. If the
          // horizon already spans a turn of at least 30 degrees, start along
          // the entry leg until a subsequent update can use a moving handoff.
          const double entry_distance = 2.0 * planner_manager_->pp_.ctrl_pt_dist;
          PathPreview entry;
          if (start_vel_.head<2>().norm() < finish_speed_ && entry_distance < planning_horizon_ &&
              previewReference(path, body_height_, odom_pos_, entry_distance, entry) &&
              entry.tangent.head<2>().normalized().dot(preview.tangent.head<2>().normalized()) <=
                  std::cos(M_PI / 6.0) && is_free(entry.position))
          {
            local_target_pt_ = entry.position;
            return;
          }
          local_target_vel_ = preview.tangent * max_vel;
          const double interval = planner_manager_->initialKnotInterval();
          shapeTurn((local_target_pt_ - start_pt_).head<2>(), start_vel_.head<2>(),
                    max_vel, max_acc, interval, local_target_vel_, start_acc_);
        }
        return;
      }
    }

    // 全局轨迹的有效执行总时长
    const double duration = planner_manager_->global_data_.global_duration_;
    // 计算一次时间步长，目前配置的 planning_horizon_ = 3.5，mxa_vel = 1.0 所以采用的是0.175
    double t_step = max_vel > 1e-6 ? planning_horizon_ / 20.0 / max_vel : 0.01;
    t_step = std::max(t_step, 0.01);

    double t_proj = 0.0;
    double min_dist_to_start = 9999.0;
    // 这个循环的作用是当车开到轨迹中间时，需要继续向前寻找下一个局部目标点
    for (double t = 0.0; t < duration; t += t_step)
    {
      Eigen::Vector3d pos_t = planner_manager_->global_data_.getPosition(t);
      double dist_to_start = (pos_t - start_pt_).norm();
      if (dist_to_start < min_dist_to_start)
      {
        min_dist_to_start = dist_to_start;
        t_proj = t;
      }
    }

    double target_t = duration;
    double total_dist = 0.0;
    bool target_found = false;
    // 找到离起点直线距离最短的轨迹点
    Eigen::Vector3d prev_pos = planner_manager_->global_data_.getPosition(t_proj);
    RCLCPP_INFO(node_->get_logger(), "最近点为 x: %2f, y: %2f, z: %2f", prev_pos[0], prev_pos[1], prev_pos[2]);

    local_target_pt_ = end_pt_;

    // 找到最近的大于规划视野的轨迹点
    for (double t = t_proj; t < duration; t += t_step)
    {
      Eigen::Vector3d pos_t = planner_manager_->global_data_.getPosition(t);
      total_dist += (pos_t - prev_pos).norm();
      if (total_dist >= planning_horizon_)
      {
        local_target_pt_ = pos_t;
        target_t = t;
        target_found = true;
        break;
      }
      prev_pos = pos_t;
    }
    RCLCPP_INFO(node_->get_logger(), "当前局部目标点为 x: %2f, y: %2f, z: %2f", local_target_pt_[0], local_target_pt_[1], local_target_pt_[2]);
    planner_manager_->global_data_.last_progress_time_ = target_found ? target_t : duration;

    auto targetOccupancy = [&](const Eigen::Vector3d &pt) {
      return planner_manager_->grid_map_->getInflateOccupancy(pt, estimateYawFromSegment(odom_pos_, pt));
    };

    // 如果局部目标点被占据，先向前查找，如果不存在空闲的点，再回退查找
    if (targetOccupancy(local_target_pt_) != 0)
    {
      bool found_free_target = false;
      double adjusted_t = target_t;

      for (double dt = 0.0; dt <= duration; dt += t_step)
      {
        double t_forward = target_t + dt;
        if (t_forward <= duration)
        {
          Eigen::Vector3d pt = planner_manager_->global_data_.getPosition(t_forward);
          if (targetOccupancy(pt) == 0)
          {
            local_target_pt_ = pt;
            adjusted_t = t_forward;
            found_free_target = true;
            break;
          }
        }

        double t_backward = target_t - dt;
        if (t_backward >= std::max(0.0, t_proj))
        {
          Eigen::Vector3d pt = planner_manager_->global_data_.getPosition(t_backward);
          if (targetOccupancy(pt) == 0)
          {
            local_target_pt_ = pt;
            adjusted_t = t_backward;
            found_free_target = true;
            break;
          }
        }
      }

      if (found_free_target)
      {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "Local target was adjusted to a nearby collision-free point");
        target_t = adjusted_t;
      }
      else
      {
        RCLCPP_WARN_THROTTLE(node_->get_logger(), *node_->get_clock(), 1000,
                             "Local target is in collision and no nearby free target was found");
      }
    }

    // Use only the current ordered segment, so the optimizer follows this portion of the route.
    std::vector<Eigen::Vector3d> local_reference;
    if (navi_mode_ == NAVI_MODE::REFERENCE_PATH && target_t > t_proj)
    {
      local_reference.push_back(start_pt_);
      const double reference_dt = std::min(t_step, 0.05);
      for (double t = t_proj; t < target_t; t += reference_dt)
      {
        const auto point = planner_manager_->global_data_.getPosition(t);
        if ((point - local_reference.back()).norm() > 1e-6)
          local_reference.push_back(point);
      }
      if ((local_target_pt_ - local_reference.back()).norm() > 1e-6)
        local_reference.push_back(local_target_pt_);
    }
    planner_manager_->setLocalReferencePath(local_reference);

    // 判断是否需要刹车
    if ((end_pt_ - local_target_pt_).norm() < braking_distance)
    {
      // local_target_vel_ = (end_pt_ - init_pt_).normalized() * planner_manager_->pp_.max_vel_ * (( end_pt_ - local_target_pt_ ).norm() / ((planner_manager_->pp_.max_vel_*planner_manager_->pp_.max_vel_)/(2*planner_manager_->pp_.max_acc_)));
      // cout << "A" << endl;
      local_target_vel_ = Eigen::Vector3d::Zero();
    }
    else
    {
      local_target_vel_ = planner_manager_->global_data_.getVelocity(target_t);
      // 小限幅
      if (local_target_vel_.norm() > max_vel)
        local_target_vel_ = local_target_vel_.normalized() * max_vel;
      // cout << "AA" << endl;
    }

    RCLCPP_INFO(node_->get_logger(), "最终目标坐标，速度: 坐标：%2f, %2f, %2f, 速度：%2f, %2f, %2f", local_target_pt_[0], local_target_pt_[1], local_target_pt_[2],
                                                                                                local_target_vel_[0], local_target_vel_[1], local_target_vel_[2]);
  }

} // namespace scan_planner
