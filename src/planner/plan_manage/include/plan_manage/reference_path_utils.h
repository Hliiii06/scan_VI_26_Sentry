#ifndef PLAN_MANAGE_REFERENCE_PATH_UTILS_H
#define PLAN_MANAGE_REFERENCE_PATH_UTILS_H

#include <cmath>
#include <string>
#include <vector>

#include <Eigen/Eigen>
#include <nav_msgs/msg/path.hpp>

namespace scan_planner
{

// A rolling window can advance farther than the arrival tolerance per update.
// Require the previous end to lie on the refreshed route, with travel remaining
// beyond it. Project onto segments so sparse routes work as well as dense ones.
inline bool extendsReferenceXY(const std::vector<Eigen::Vector3d> &route,
                               const Eigen::Vector3d &previous_end,
                               const Eigen::Vector3d &body, double tolerance)
{
  if (route.size() < 2) return false;
  const Eigen::Vector2d old_direction = (previous_end - body).head<2>();
  const Eigen::Vector2d extension = (route.back() - previous_end).head<2>();
  if (old_direction.squaredNorm() < 1e-12 || old_direction.dot(extension) < 0.0)
    return false;
  for (size_t i = 1; i < route.size(); ++i)
  {
    const Eigen::Vector2d segment = (route[i] - route[i - 1]).head<2>();
    const double length2 = segment.squaredNorm();
    if (length2 < 1e-12 || segment.dot(extension) <= 0.0) continue;
    const Eigen::Vector2d delta = (previous_end - route[i - 1]).head<2>();
    const double t = delta.dot(segment) / length2;
    if (t >= 0.0 && t < 1.0 && (delta - t * segment).norm() <= tolerance)
      return true;
  }
  return false;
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
