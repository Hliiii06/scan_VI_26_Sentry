#ifndef BSPLINE_OPT_REFERENCE_PATH_COST_H
#define BSPLINE_OPT_REFERENCE_PATH_COST_H

#include <algorithm>
#include <cmath>
#include <vector>
#include <Eigen/Eigen>

namespace scan_planner
{

// Sample an ordered route at uniform arc-length intervals, including both endpoints.
inline std::vector<Eigen::Vector3d> resampleReferencePath(
    const std::vector<Eigen::Vector3d> &path, size_t count)
{
  if (path.empty() || count == 0) return {};
  std::vector<double> lengths(path.size(), 0.0);
  for (size_t i = 1; i < path.size(); ++i)
    lengths[i] = lengths[i - 1] + (path[i] - path[i - 1]).norm();
  std::vector<Eigen::Vector3d> samples(count, path.front());
  if (count == 1 || lengths.back() < 1e-9) return samples;
  size_t segment = 1;
  for (size_t i = 1; i < count; ++i)
  {
    const double distance = lengths.back() * i / (count - 1);
    while (segment + 1 < path.size() && lengths[segment] <= distance)
      ++segment;
    const double length = lengths[segment] - lengths[segment - 1];
    const double ratio = length > 1e-9 ?
        std::clamp((distance - lengths[segment - 1]) / length, 0.0, 1.0) : 0.0;
    samples[i] = (1.0 - ratio) * path[segment - 1] + ratio * path[segment];
  }
  samples.back() = path.back();
  return samples;
}

// Fit actual cubic B-spline knot positions, rather than forcing its control polygon onto the route.
// The Z profile remains supplied by the reference/terrain; ground-robot optimization changes XY.
inline double referenceKnotCost(const Eigen::MatrixXd &controls,
                               const std::vector<Eigen::Vector3d> &reference,
                               Eigen::MatrixXd &gradient)
{
  gradient = Eigen::MatrixXd::Zero(3, controls.cols());
  if (controls.cols() < 3 || reference.size() != static_cast<size_t>(controls.cols() - 2))
    return 0.0;
  double cost = 0.0;
  for (int i = 1; i + 1 < controls.cols(); ++i)
  {
    const Eigen::Vector3d position =
        (controls.col(i - 1) + 4.0 * controls.col(i) + controls.col(i + 1)) / 6.0;
    const Eigen::Vector2d error = position.head<2>() - reference[i - 1].head<2>();
    cost += error.squaredNorm();
    const Eigen::Vector3d derivative(2.0 * error.x(), 2.0 * error.y(), 0.0);
    gradient.col(i - 1) += derivative / 6.0;
    gradient.col(i) += 4.0 * derivative / 6.0;
    gradient.col(i + 1) += derivative / 6.0;
  }
  return cost;
}

inline double referencePathCost(const Eigen::MatrixXd &controls,
                                const std::vector<Eigen::Vector3d> &path,
                                Eigen::MatrixXd &gradient)
{
  if (path.size() < 2 || controls.cols() < 3)
  {
    gradient = Eigen::MatrixXd::Zero(3, controls.cols());
    return 0.0;
  }
  return referenceKnotCost(controls, resampleReferencePath(path, controls.cols() - 2), gradient);
}

}  // namespace scan_planner
#endif
