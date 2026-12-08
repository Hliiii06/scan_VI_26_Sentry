#pragma once

#include <bspline_opt/reference_path_cost.h>
#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

namespace scan_planner
{
// B-spline parameterization builds a dense matrix. Bound samples before allocating it.
constexpr size_t kMaxInitializationPoints = 512;

inline bool sampleInitialPolyline(const std::vector<Eigen::Vector3d> &points,
                                  double spacing,
                                  std::vector<Eigen::Vector3d> &samples,
                                  std::string &error)
{
  samples.clear();
  if (points.size() < 2 || points.size() > kMaxInitializationPoints ||
      !std::isfinite(spacing) || spacing <= 1e-6)
  {
    error = "invalid initial polyline or spacing";
    return false;
  }
  double length = 0.0;
  for (size_t i = 0; i < points.size(); ++i)
  {
    if (!points[i].allFinite())
    {
      error = "initial polyline contains non-finite positions";
      return false;
    }
    if (i) length += (points[i] - points[i - 1]).norm();
  }
  if (!std::isfinite(length) || length <= 1e-8 ||
      length / spacing > kMaxInitializationPoints - 1)
  {
    error = "initial polyline is degenerate or exceeds the sample limit";
    return false;
  }
  const size_t count = std::max<size_t>(7, static_cast<size_t>(std::ceil(length / spacing)) + 1);
  samples = resampleReferencePath(points, count);
  return true;
}
}  // namespace scan_planner
