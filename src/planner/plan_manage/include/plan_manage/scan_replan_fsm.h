#ifndef _SCAN_REPLAN_FSM_H_
#define _SCAN_REPLAN_FSM_H_

#include <Eigen/Eigen>
#include <plan_manage/ground_height_map.h>
#include <algorithm>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <iostream>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>
#include <scan_planner_msgs/msg/task_authorization.hpp>
#include <scan_planner_msgs/msg/execution_status.hpp>
#include <vector>
#include <visualization_msgs/msg/marker.hpp>

#include <bspline_opt/bspline_optimizer.h>
#include <plan_env/grid_map.h>
#include <scan_planner_msgs/msg/bspline.hpp>
#include <scan_planner_msgs/msg/data_disp.hpp>
#include <plan_manage/planner_manager.h>
#include <plan_manage/recovery_gate.h>
#include <scan_planner_msgs/msg/reference_path.hpp>
#include <scan_planner_msgs/msg/recovery_status.hpp>
#include <traj_utils/planning_visualization.h>

using std::vector;

namespace scan_planner
{

  class SCANReplanFSM
  {

  private:
    /* ---------- flag ---------- */
    enum FSM_EXEC_STATE
    {
      INIT,
      WAIT_TARGET,
      GEN_NEW_TRAJ,
      REPLAN_TRAJ,
      EXEC_TRAJ,
      EMERGENCY_STOP
    };
    enum NAVI_MODE
    {
      MANUAL_TARGET = 1,
      PRESET_TARGET = 2,
      REFERENCE_PATH = 3,
    };

    /* planning utils */
    SCANPlannerManager::Ptr planner_manager_;
    PlanningVisualization::Ptr visualization_;
    scan_planner_msgs::msg::DataDisp data_disp_;

    /* parameters */
    int navi_mode_; // 1 manual select, 2 hard code
    double no_replan_thresh_, replan_thresh_;
    double waypoint_reached_distance_{0.5};
    std::vector<Eigen::Vector3d> preset_waypoints_;
    int waypoint_num_;
    double planning_horizon_;
    double emergency_time_;
    double rviz_goal_height_;
    // 地形跟随：提供地面高度网格后，Mode 1 的目标高度取「目标处地面 + 机体高度」，
    // 而不是初始位姿的 z（后者在有坡度的地面上会落在错误高度）。
    scan_planner::GroundHeightMap ground_map_;
    bool terrain_following_{false};
    double self_inflation_z_up_, self_inflation_z_down_;
    double self_double_cylinder_radius_, self_double_cylinder_offset_;
    // 与 GridMap 碰撞包络一致的安全余量，使 RViz 显示与碰撞检查同一语义。
    double self_safety_margin_{0.0};
    double body_height_;
    std::string self_inflation_frame_id_;

    /* planning data */
    bool trigger_, have_target_, have_odom_;
    bool preset_started_{false};
    bool rviz_height_ready_;
    bool go2_execution_frozen_;
    // 取消请求标志：在 execFSMCallback 中统一处理，保证状态机时序一致。
    bool reset_requested_{false};
    bool enable_fail_safe_, need_hover_stop_;
    FSM_EXEC_STATE exec_state_;
    int continuously_called_times_{0};
    int replan_fail_count_{0};
    int max_replan_fail_count_{1000};
    RecoveryGate recovery_gate_;
    bool recovery_candidate_ready_{false}, validating_recovery_{false};
    scan_planner_msgs::msg::ReferencePath::ConstSharedPtr reference_path_;
    std::vector<Eigen::Vector3d> recovery_waypoints_;
    Eigen::Vector3d mission_goal_ground_{Eigen::Vector3d::Zero()};
    rclcpp::Time recovery_path_stamp_{0, 0, RCL_ROS_TIME};
    rclcpp::Time last_odom_receive_time_{0, 0, RCL_ROS_TIME};
    rclcpp::Time normal_paths_after_{0, 0, RCL_ROS_TIME};
    double recovery_path_max_age_{1.0}, recovery_odom_timeout_{0.5};
    rclcpp::Time last_freeze_update_time_;

    Eigen::Vector3d odom_pos_, odom_vel_, odom_acc_; // odometry state
    Eigen::Quaterniond odom_orient_;

    Eigen::Vector3d init_pt_, start_pt_, start_vel_, start_acc_, start_yaw_; // start state
    Eigen::Vector3d end_pt_, end_vel_;                                       // goal state
    Eigen::Vector3d local_target_pt_, local_target_vel_;                     // local target state
    std::vector<Eigen::Vector3d> active_waypoints_;
    int current_wp_;

    bool flag_escape_emergency_;

    /* ROS utils */
    rclcpp::Node *node_{nullptr};
    rclcpp::TimerBase::SharedPtr exec_timer_, safety_timer_;
    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_, goal_3d_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
    rclcpp::Subscription<scan_planner_msgs::msg::ReferencePath>::SharedPtr path_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr go2_execution_frozen_sub_;
    rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr reset_sub_;
    // 任务授权：取消后必须重新授权才允许执行。仅靠时间戳推断新旧任务不完整，
    // 因此增加显式信号；transient_local 保证后启动的执行端也能收到当前状态。
    rclcpp::Publisher<scan_planner_msgs::msg::TaskAuthorization>::SharedPtr task_active_pub_;
    bool task_active_{false};
    using Status = scan_planner_msgs::msg::ExecutionStatus;
    rclcpp::Subscription<Status>::SharedPtr status_sub_;
    // Keep the last mission ID after reset/completion to reject delayed updates.
    uint64_t mission_id_{0};
    bool mission_open_{false};
    uint64_t reference_version_{0};
    uint8_t execution_state_{Status::TRACKING};
    double finish_dist_, finish_speed_, handoff_distance_, handoff_velocity_;
    bool atGoal() const;
    void retireTrajectory();
    void finishGoal();
    void statusCallback(Status::ConstSharedPtr msg);
    rclcpp::Publisher<scan_planner_msgs::msg::RecoveryStatus>::SharedPtr recovery_status_pub_;
    uint32_t task_counter_{0};   // 每接受一个新任务自增，用于让执行端区分新旧授权
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr planner_heartbeat_pub_;
    rclcpp::Publisher<scan_planner_msgs::msg::Bspline>::SharedPtr bspline_pub_;
    rclcpp::Publisher<scan_planner_msgs::msg::DataDisp>::SharedPtr data_disp_pub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr self_inflation_pub_;

    /* helper functions */
    bool callReboundReplan(bool flag_use_poly_init, bool flag_randomPolyTraj); // front-end and back-end method
    bool planFromCurrentTraj(bool allow_reuse = true);
    void setStartStateFromOdomOrCurrentTraj();

    /* return value: std::pair< Times of the same state be continuously called, current continuously called state > */
    void changeFSMExecState(FSM_EXEC_STATE new_state, string pos_call);
    std::pair<int, SCANReplanFSM::FSM_EXEC_STATE> timesOfConsecutiveStateCalls();
    void printFSMExecState();

    void planGlobalTrajbyGivenWps();
    bool planGlobalTrajByWaypoints(const std::vector<Eigen::Vector3d> &waypoints);
    bool planNextWaypoint();
    bool isWaypointSequenceMode() const;
    bool adjustGlobalTargetIfOccupied();
    void getLocalTarget();
    void finishProcess();
    void tryRecoveryCandidate();
    void publishRecoveryStatus(uint8_t state, const std::string &reason);
    void publishLocalTrajectory();
    void publishSelfInflationMarker();
    double getOdomYaw() const;
    double estimateYawFromSegment(const Eigen::Vector3d &from, const Eigen::Vector3d &to) const;
    void updateLocalTrajTimeFreeze();

    /* ROS functions */
    void execFSMCallback();
    void checkCollisionCallback();
    void manualGoalCallback(const geometry_msgs::msg::PoseStamped::ConstSharedPtr &msg,
                            bool use_message_height);
    void pathCallback(const scan_planner_msgs::msg::ReferencePath::ConstSharedPtr &msg);
    void odometryCallback(const nav_msgs::msg::Odometry::ConstSharedPtr &msg);
    void go2ExecutionFrozenCallback(const std_msgs::msg::Bool::ConstSharedPtr &msg);
    void resetCallback(const std_msgs::msg::Bool::ConstSharedPtr &msg);
    void resetTask();
    void publishTaskActive(bool active);

    bool checkCollision();

  public:
    SCANReplanFSM(/* args */)
    {
    }
    ~SCANReplanFSM()
    {
    }

    void init(rclcpp::Node *node);

    EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  };

} // namespace scan_planner

#endif
