#pragma once

#include "super_lio/common/ds.h"
#include <algorithm>
#include <array>
#include <cmath>
#include <vector>

namespace LI2Sup {

// Super-LIO uses a constant precision of 1000 m^-2 for a point-to-plane residual.
constexpr double kPlaneVariance = 1.e-3;

// Increase variance with the beam footprint. The ray must start at the LiDAR
// origin, even though deskewed points and the normal are in IMU coordinates.
inline double planePrecision(const BASIC::V3d& ray, const BASIC::V3d& normal,
                             double grazing_noise_m, double range_variance = 0.,
                             double beam_sin_squared = 0.) {
  if (grazing_noise_m == 0. && range_variance == 0. && beam_sin_squared == 0.)
    return 1. / kPlaneVariance;
  const double range2 = ray.squaredNorm();
  if (!(range2 > 1.e-12)) return 0.;
  const double dot = ray.dot(normal);
  const double cos2 = std::clamp(dot * dot / range2, 0., 1.);
  const double tan2 = (1. - cos2) / std::max(cos2, .01);
  // Project VINA's radial and transverse beam covariance onto the map
  // normal directly. No unstable tangent basis is needed for horizontal rays.
  const double variance = kPlaneVariance + grazing_noise_m * grazing_noise_m * tan2 +
                          range_variance * cos2 + range2 * beam_sin_squared * (1. - cos2);
  return std::max(.04 / kPlaneVariance, 1. / variance);
}

inline bool refreshPlane(const BASIC::V3& initial, const BASIC::V3& current,
                         double resolution, bool valid, const std::array<double, 4>& plane) {
  // Use floor on both sides of zero, as in OctVoxMap::insert.
  const float inverse = 1. / resolution;
  if (((initial * inverse).array().floor() != (current * inverse).array().floor()).any())
    return true;
  if (!valid) return (current - initial).squaredNorm() >= 0.01 * 0.01;
  const double residual = Eigen::Map<const BASIC::V3d>(plane.data()).dot(current.cast<double>()) + plane[3];
  return residual * residual > 9. * kPlaneVariance;
}

// Motion between adjacent IMU integration states. Handle out-of-order beams
// independently and clamp points outside the supported time interval.
inline BASIC::V3 deskewPoint(const std::vector<DynamicState>& states, double stamp,
                             const BASIC::V3& point_imu) {
  const auto& end = states.back();
  if (!std::isfinite(stamp) || stamp >= end.time || states.size() == 1) return point_imu;
  const auto right = std::upper_bound(states.begin(), states.end(), stamp,
      [](double t, const DynamicState& state) { return t < state.time; });
  if (right == states.begin())
    return end.R.transpose() * (right->R * point_imu + (right->p - end.p));
  const auto& left = *std::prev(right);
  const double dt = stamp - left.time;
  const BASIC::Quat rotation = BASIC::Quat(left.R).slerp(
      dt / (right->time - left.time), BASIC::Quat(right->R));
  const BASIC::V3 position = left.p + dt * left.v + (.5 * dt * dt) * right->a;
  return end.R.transpose() * (rotation.toRotationMatrix() * point_imu + (position - end.p));
}

}  // namespace LI2Sup
