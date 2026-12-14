#ifndef PLAN_MANAGE_REFERENCE_PATH_UTILS_H
#define PLAN_MANAGE_REFERENCE_PATH_UTILS_H

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Eigen>
#include <nav_msgs/msg/path.hpp>

namespace scan_planner
{

struct PathPreview
{
  Eigen::Vector3d position;
  Eigen::Vector3d tangent;
  double remaining;
};

// Follow the ordered input polyline. A smooth global interpolant can overshoot
// a sparse corner, and downsampling can remove the vertex altogether.
inline bool previewReference(const nav_msgs::msg::Path &path, double height,
                             const Eigen::Vector3d &body, double horizon, PathPreview &result)
{
  const auto point = [&](size_t i) {
    const auto &p = path.poses[i].pose.position;
    return Eigen::Vector3d(p.x, p.y, p.z + height);
  };
  if (path.poses.size() < 2 || !(horizon > 0.0)) return false;
  double nearest = std::numeric_limits<double>::infinity();
  double arc = 0.0, projection = 0.0;
  for (size_t i = 1; i < path.poses.size(); ++i)
  {
    const Eigen::Vector3d a = point(i - 1), delta = point(i) - a;
    const double length = delta.norm();
    if (length < 1e-6) continue;
    const double along = std::clamp((body - a).dot(delta) / length, 0.0, length);
    const double distance = (body - a - delta * (along / length)).squaredNorm();
    if (distance < nearest)
    {
      nearest = distance;
      projection = arc + along;
    }
    arc += length;
  }
  if (!std::isfinite(nearest)) return false;
  double ahead = projection + horizon;
  if (ahead >= arc)
  {
    result = {point(path.poses.size() - 1), Eigen::Vector3d::Zero(), 0.0};
    return true;
  }
  for (size_t i = 1; i < path.poses.size(); ++i)
  {
    const Eigen::Vector3d a = point(i - 1), delta = point(i) - a;
    const double length = delta.norm();
    if (length < 1e-6) continue;
    if (ahead <= length)
    {
      result = {a + delta * (ahead / length), delta / length, arc - projection - horizon};
      return true;
    }
    ahead -= length;
  }
  return false;
}

// In the incoming velocity frame the initial lateral speed is zero. For a
// quintic with zero boundary accelerations, initial lateral jerk changes sign
// at v_end = 2.5 * displacement / duration. Use this as a seed bound, not a
// guarantee on the optimized spline. Leave longitudinal speed unchanged.
inline void shapeTurn(const Eigen::Vector2d &delta, const Eigen::Vector2d &velocity,
                      double max_speed, double max_acc, double interval, Eigen::Vector3d &target_velocity,
                      Eigen::Vector3d &acceleration)
{
  const double length = delta.norm();
  if (length < 1e-6 || velocity.norm() < 1e-6 || target_velocity.head<2>().norm() < 1e-6)
    return;
  const double duration = length < max_speed * max_speed / max_acc
      ? 2.0 * std::sqrt(length / max_acc) : length / max_speed + max_speed / max_acc;
  const Eigen::Vector2d lateral = velocity.unitOrthogonal();
  const double bound = 2.5 * delta.dot(lateral) / duration;
  const double requested = target_velocity.head<2>().dot(lateral);
  const double limited = std::clamp(requested, std::min(0.0, bound), std::max(0.0, bound));
  target_velocity.head<2>() += lateral * (limited - requested);

  // Shed velocity across the outgoing line before reaching it. Never change
  // the measured/inherited start velocity to pretend we have already braked.
  if (target_velocity.head<2>().norm() < 1e-6) return;
  const Eigen::Vector2d normal = target_velocity.head<2>().unitOrthogonal();
  const double crossing = velocity.dot(normal);
  const double distance = delta.dot(normal);
  if (crossing * distance <= 0.0 || std::abs(distance) < 1e-6) return;
  // The same quintic bound applies backwards from the outgoing tangent.
  // Introduce braking progressively instead of cutting the inside corner early.
  const double weight = std::min(1.0, crossing * duration / (2.5 * distance));
  // Near the line, v²/(2d) can request full braking for millimetres of error.
  // Do not introduce enough acceleration to reverse speed in one knot interval.
  const double brake = -crossing * std::min(weight * crossing / (2.0 * distance), 1.0 / interval);
  const double current = acceleration.head<2>().dot(normal);
  if ((brake - current) * crossing < 0.0)
  {
    acceleration.head<2>() += normal * (brake - current);
    const double norm = acceleration.head<2>().norm();
    if (norm > max_acc) acceleration.head<2>() *= max_acc / norm;
  }
}

inline bool prepareReferenceWaypoints(
    const nav_msgs::msg::Path &path,
    double body_height,
    double min_distance,
    std::vector<Eigen::Vector3d> &waypoints,
    std::string *error = nullptr)
{
  waypoints.clear();
  if (path.poses.empty())
  {
    if (error) *error = "reference path is empty";
    return false;
  }
  if (!std::isfinite(body_height) || !std::isfinite(min_distance) || min_distance < 0.0)
  {
    if (error) *error = "body height and minimum distance must be finite and non-negative";
    return false;
  }

  waypoints.reserve(path.poses.size());
  Eigen::Vector3d final_waypoint;
  Eigen::Vector3d last_waypoint;
  bool first = true;

  for (const auto &pose_stamped : path.poses)
  {
    const auto &position = pose_stamped.pose.position;
    if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
        !std::isfinite(position.z))
    {
      waypoints.clear();
      if (error) *error = "reference path contains a non-finite coordinate";
      return false;
    }

    Eigen::Vector3d waypoint(position.x, position.y, position.z + body_height);
    final_waypoint = waypoint;
    if (first || (waypoint - last_waypoint).norm() >= min_distance)
    {
      waypoints.push_back(waypoint);
      last_waypoint = waypoint;
      first = false;
    }
  }

  if ((waypoints.back() - final_waypoint).norm() > 1e-6)
    waypoints.push_back(final_waypoint);

  if (waypoints.size() < 2)
  {
    waypoints.clear();
    if (error) *error = "reference path requires at least two distinct points";
    return false;
  }
  return true;
}

}  // namespace scan_planner

#endif  // PLAN_MANAGE_REFERENCE_PATH_UTILS_H
