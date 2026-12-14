// 任务适配层（C++）：把任意坐标系的 Mode 1 目标 / Mode 3 路线转换到规划系。
// 与 Python 版 semantics 一致：空 frame 默认拒绝（除非 empty_frame_is_planning）、未知 frame 拒绝、
// 时间戳（未来容差 / 来源年龄）检查、逐点变换、输出 header 改为规划系。
#include <cmath>
#include <chrono>
#include <memory>
#include <optional>
#include <string>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <scan_planner_msgs/msg/reference_path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace sentry_scan_adapter_cpp {

class TaskAdapter : public rclcpp::Node {
 public:
  TaskAdapter() : Node("task_adapter") {
    // 各个话题的topic，注册成参数方便进行修改
    planning_frame_ = declare_parameter<std::string>("planning_frame", "odom");
    goal_in_topic_ = declare_parameter<std::string>("goal_in_topic", "task/goal_in");
    goal_out_topic_ = declare_parameter<std::string>("goal_out_topic", "goal");
    goal_3d_in_topic_ = declare_parameter<std::string>("goal_3d_in_topic", "task/goal_3d_in");
    goal_3d_out_topic_ = declare_parameter<std::string>("goal_3d_out_topic", "goal_3d");
    path_in_topic_ = declare_parameter<std::string>("path_in_topic", "task/path_in");
    path_out_topic_ = declare_parameter<std::string>("path_out_topic", "initial_path");
    tf_lookup_timeout_ = declare_parameter<double>("tf_lookup_timeout", 0.0);
    tf_future_tolerance_ = declare_parameter<double>("tf_future_tolerance", 0.15);
    max_source_age_ = declare_parameter<double>("max_source_age", 1.0);
    max_future_stamp_ = declare_parameter<double>("max_future_stamp", 0.05);
    empty_frame_is_planning_ = declare_parameter<bool>("empty_frame_is_planning", false);

    // tf组件
    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // 各种订阅者、发布者
    goal_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(goal_out_topic_, 1);
    goal_3d_pub_ = create_publisher<geometry_msgs::msg::PoseStamped>(goal_3d_out_topic_, 1);
    auto latch = rclcpp::QoS(rclcpp::KeepLast(1)).reliable().transient_local();
    path_pub_ = create_publisher<scan_planner_msgs::msg::ReferencePath>(path_out_topic_, latch);
    goal_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        goal_in_topic_, 1,
        [this](geometry_msgs::msg::PoseStamped::SharedPtr msg) { on_goal(msg, false); });
    goal_3d_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
        goal_3d_in_topic_, 1,
        [this](geometry_msgs::msg::PoseStamped::SharedPtr msg) { on_goal(msg, true); });
    path_sub_ = create_subscription<scan_planner_msgs::msg::ReferencePath>(
        path_in_topic_, 1, [this](scan_planner_msgs::msg::ReferencePath::SharedPtr msg) { on_path(msg); });

    RCLCPP_WARN(get_logger(),
                "Task adapter (C++) ready: RViz '%s' -> '%s', 3D '%s' -> '%s', '%s' -> '%s'; inputs are transformed "
                "into '%s' at their message stamp. Unknown/empty frames are rejected.",
                goal_in_topic_.c_str(), goal_out_topic_.c_str(),
                goal_3d_in_topic_.c_str(), goal_3d_out_topic_.c_str(), path_in_topic_.c_str(),
                path_out_topic_.c_str(), planning_frame_.c_str());
  }

 private:
  // 获取当前时间戳具体时间
  static double stamp_s(const std_msgs::msg::Header &header) {
    return static_cast<double>(header.stamp.sec) +
           static_cast<double>(header.stamp.nanosec) * 1e-9;
  }
  
  // 检查时间戳有效性，需要落在当前系统时间的范围内 now - max_source_age <= stamp <= now + max_future_stamp
  bool stamp_ok(const std::string &what, const std_msgs::msg::Header &header) {
    const double stamp = stamp_s(header);
    const double now = get_clock()->now().seconds();
    if (!std::isfinite(stamp) || stamp <= 0.0) {
      RCLCPP_WARN(get_logger(), "%s rejected: missing/invalid header.stamp", what.c_str());
      return false;
    }
    if (stamp > now + max_future_stamp_) {
      RCLCPP_WARN(get_logger(), "%s rejected: stamp %.3f is in the future (limit %.3f)",
                  what.c_str(), stamp, max_future_stamp_);
      return false;
    }
    if ((now - stamp) > max_source_age_) {
      RCLCPP_WARN(get_logger(), "%s rejected: source stamp is %.3fs old (limit %.3fs)",
                  what.c_str(), now - stamp, max_source_age_);
      return false;
    }
    return true;
  }

  // optional 代表这个函数可能返回一个值，也可能返回空
  std::optional<geometry_msgs::msg::TransformStamped> frame_transform(const std::string &what, const std_msgs::msg::Header &header) {
    // 第一种情况，收到的消息frame_id为空，默认为当前规划系
    if (header.frame_id.empty()) {
      if (empty_frame_is_planning_) {
        return std::nullopt;  // 空 frame 视为规划系（调用方不再变换）
      }
      RCLCPP_WARN(get_logger(),
                  "%s rejected: empty header.frame_id (set empty_frame_is_planning only after "
                  "confirming the publisher really uses the planning frame)",
                  what.c_str());
      return std::nullopt;
    }

    // 第二种情况，收到的消息的frame_id就是当前规划系，也直接返回空值
    if (header.frame_id == planning_frame_) {
      return std::nullopt;
    }

    // 第三种情况，消息的frame_id和当前的规划系不同，需要做变换
    // 记录时间戳时间，用于后面变换的查询时间点
    const double stamp = stamp_s(header);
    // 目前设置的是查不到TF就直接抛出异常，不进行等待/延迟
    try {
      return tf_buffer_->lookupTransform(
          planning_frame_, header.frame_id,
          tf2::TimePoint(std::chrono::nanoseconds(static_cast<int64_t>(stamp * 1e9))),
          tf2::durationFromSec(tf_lookup_timeout_));
    } catch (const tf2::TransformException &exc) {
      const std::string message = exc.what();
      // 查找原因里面是否是因为TF更新稍慢的原因
      if (message.find("extrapolation") != std::string::npos ||message.find("future") != std::string::npos) {
        // 查找当前最新的TF
        try {
          auto latest = tf_buffer_->lookupTransform(planning_frame_, header.frame_id,
                                                    tf2::TimePointZero,
                                                    tf2::durationFromSec(tf_lookup_timeout_));
          
          // 如果满足延迟要求，则使用这个时刻的TF变换                                     
          const double delay = stamp - stamp_s(latest.header);
          if (delay >= 0.0 && delay <= tf_future_tolerance_) {
            return latest;
          }
        } catch (const tf2::TransformException &) {
          // 这里再次抛出异常就不写报错了，在后面进行统一报错
        }
      }
      // 变换报错
      RCLCPP_WARN(get_logger(),
                  "%s rejected: cannot transform '%s' into '%s' at %.3f (no TF: %s); "
                  "unknown frames are never passed through",
                  what.c_str(), header.frame_id.c_str(), planning_frame_.c_str(), stamp,
                  message.c_str());
      return std::nullopt;
    }
  }

  bool transform_pose(const std::string &what, geometry_msgs::msg::PoseStamped &pose) {
    // 如果规划系和消息的frame_id相同，提前返回true，不再经过frame_transform的检查；或者提前配置了消息的frame_id会为空，把当前规划系设为消息的frame_id，返回true
    if (pose.header.frame_id == planning_frame_ || (empty_frame_is_planning_ && pose.header.frame_id.empty())) {
      pose.header.frame_id = planning_frame_;
      return true;
    }

    // 如果消息的frame_id和规划系不同，进入frame_transform
    auto tf = frame_transform(what, pose.header);
    if (!tf) {
      return false;
    }

    // 对这个消息点也就是pose进行变换
    geometry_msgs::msg::PoseStamped out;
    tf2::doTransform(pose, out, tf.value());
    pose = out;
    pose.header.frame_id = planning_frame_;
    return true;
  }

  void on_goal(const geometry_msgs::msg::PoseStamped::SharedPtr msg, bool is_3d) {
    // 这个what只是单纯为了测试用的，需要Rviz goal和3D goal两种不同的发布方式
    const std::string what = is_3d ? "3D goal" : "RViz goal";

    // 开始进行检查
    const auto &p = msg->pose.position;
    // 先检查坐标合理性
    if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z)) {
      RCLCPP_WARN(get_logger(), "%s rejected: non-finite coordinates", what.c_str());
      return;
    }
    // 再检查时间戳
    if (!stamp_ok(what, msg->header)) {
      return;
    }

    // 解引用PoseStamped指针msg
    geometry_msgs::msg::PoseStamped pose = *msg;
    // 检查是否需要变换
    const std::string from = pose.header.frame_id.empty() ? "<empty>" : pose.header.frame_id;
    if (!transform_pose(what, pose)) {
      return;
    }

    // 根据is_3d的值选择发布者
    (is_3d ? goal_3d_pub_ : goal_pub_)->publish(pose);
    RCLCPP_WARN(get_logger(), "%s %s (%.3f, %.3f, %.3f) -> %s (%.3f, %.3f, %.3f)",
                what.c_str(), from.c_str(), msg->pose.position.x, msg->pose.position.y, msg->pose.position.z,
                planning_frame_.c_str(), pose.pose.position.x, pose.pose.position.y,
                pose.pose.position.z);
  }

  // mode3 路径发布
  void on_path(const scan_planner_msgs::msg::ReferencePath::SharedPtr envelope) {
    using Reference = scan_planner_msgs::msg::ReferencePath;
    if (envelope->mission_id == 0 ||
        (envelope->type != Reference::NORMAL && envelope->type != Reference::RECOVERY) ||
        (envelope->type == Reference::NORMAL && envelope->recovery_id != 0) ||
        (envelope->type == Reference::RECOVERY && envelope->recovery_id == 0)) {
      RCLCPP_WARN(get_logger(), "path rejected: invalid mission_id/type/recovery_id");
      return;
    }
    const auto *msg = &envelope->path;
    // 检查是否有消息
    if (msg->poses.empty()) {
      RCLCPP_WARN(get_logger(), "path rejected: empty path");
      return;
    }
    // 检查时间戳
    if (!stamp_ok("path", msg->header)) {
      return;
    }

    // 准备发布的消息
    // 目前是空的Path消息
    nav_msgs::msg::Path out;
    out.header.stamp = msg->header.stamp;
    out.header.frame_id = planning_frame_;
    // 对每一个pose做检查和变换
    for (const auto &input_pose : msg->poses) {
      geometry_msgs::msg::PoseStamped pose = input_pose;
      if (pose.header.frame_id.empty()) {
        pose.header = msg->header;
      }
      const auto &point = pose.pose.position;
      if (!std::isfinite(point.x) || !std::isfinite(point.y) || !std::isfinite(point.z) ||
          !stamp_ok("path pose", pose.header) || !transform_pose("path pose", pose)) {
        return;
      }
      out.poses.push_back(pose);
    }

    // 发布给SCAN的initial_path
    Reference transformed;
    transformed.type = envelope->type;
    transformed.mission_id = envelope->mission_id;
    transformed.recovery_id = envelope->recovery_id;
    transformed.path = std::move(out);
    path_pub_->publish(transformed);
    RCLCPP_WARN(get_logger(), "path %s (%zu poses) -> %s", msg->header.frame_id.c_str(),
                transformed.path.poses.size(), planning_frame_.c_str());
  }

  std::string planning_frame_, goal_in_topic_, goal_out_topic_, path_in_topic_, path_out_topic_;
  std::string goal_3d_in_topic_, goal_3d_out_topic_;
  double tf_lookup_timeout_{}, tf_future_tolerance_{}, max_source_age_{}, max_future_stamp_{};
  bool empty_frame_is_planning_{};
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr goal_sub_, goal_3d_sub_;
  rclcpp::Subscription<scan_planner_msgs::msg::ReferencePath>::SharedPtr path_sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr goal_pub_, goal_3d_pub_;
  rclcpp::Publisher<scan_planner_msgs::msg::ReferencePath>::SharedPtr path_pub_;
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
};

}  // namespace sentry_scan_adapter_cpp

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<sentry_scan_adapter_cpp::TaskAdapter>());
  rclcpp::shutdown();
  return 0;
}
