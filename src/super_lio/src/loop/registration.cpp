#include "super_lio/loop/registration.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <Eigen/Eigenvalues>
#include <kiss_matcher/KISSMatcher.hpp>
#include <small_gicp/registration/registration_helper.hpp>
#include <tbb/task_arena.h>

namespace super_loop {
namespace {

using Tree = small_gicp::KdTree<small_gicp::PointCloud>;

bool usable(const Cloud& cloud) {
  return cloud.size() >= 32 && std::all_of(cloud.begin(), cloud.end(), [](const auto& point) {
    return point.allFinite() && std::isfinite(point.squaredNorm());
  });
}

bool rigid(const Pose& pose) {
  return pose.matrix().allFinite() && pose.linear().isUnitary(1e-5) &&
         pose.linear().determinant() > 0.;
}

struct Support {
  int count = 0;
  double ratio = 0.;
  double sum_sq = 0.;
};

// GICP reports a Mahalanobis cost. Recompute distances in metres on the
// sampled clouds to compare candidates with different geometry and density.
Support support(const Tree& tree, const small_gicp::PointCloud& points,
                const Pose& pose, double radius) {
  Support result;
  for (const auto& point : points.points) {
    std::size_t index;
    double dist2;
    if (tree.nearest_neighbor_search(pose * point, &index, &dist2) && dist2 <= radius * radius) {
      ++result.count;
      result.sum_sq += dist2;
    }
  }
  result.ratio = static_cast<double>(result.count) / points.size();
  return result;
}

}  // namespace

bool validRegistrationOptions(const RegistrationOptions& o) {
  const auto positive = [](double x) { return std::isfinite(x) && x > 0.; };
  return positive(o.voxel_size) && positive(o.kiss_voxel) && o.kiss_voxel >= .005 &&
         o.min_kiss_inliers >= 3 && positive(o.min_overlap) && o.min_overlap <= 1. &&
         positive(o.max_rmse) && positive(o.verification_radius) &&
         positive(o.weak_ratio) && o.weak_ratio < 1. && positive(o.sigma_translation) &&
         positive(o.sigma_rotation);
}

int registrationInformation(const Matrix6& hessian, const RegistrationOptions& o,
                            Matrix6& information) {
  if (!validRegistrationOptions(o) || !hessian.allFinite()) return -1;

  // In dimensionless coordinates one rotation/translation step is one
  // nominal sigma. Only use the *shape* of H: overlapping points in a
  // submap are correlated, and H grows with point count.
  Eigen::Matrix<double, 6, 1> scale;
  scale.head<3>().setConstant(o.sigma_rotation);
  scale.tail<3>().setConstant(o.sigma_translation);
  const Matrix6 normalized = scale.asDiagonal() * (.5 * hessian + .5 * hessian.transpose()) *
                             scale.asDiagonal();
  if (!normalized.allFinite()) return -1;
  Eigen::SelfAdjointEigenSolver<Matrix6> eig(normalized);
  if (eig.info() != Eigen::Success || !eig.eigenvalues().allFinite()) return -1;
  const double peak = eig.eigenvalues().maxCoeff();
  if (peak <= 0. || eig.eigenvalues().minCoeff() < -1e-8 * peak) return -1;
  const auto ratios = (eig.eigenvalues().array() / peak).eval();
  const int weak = static_cast<int>((ratios < o.weak_ratio).count());
  // A small positive floor keeps the factor invertible. A direction
  // ten times weaker than the threshold receives 1% of nominal precision.
  Matrix6 weights = Matrix6::Identity();
  if (o.adaptive && weak) {
    const auto gain = (ratios / o.weak_ratio).max(0.).min(1.).square().max(1e-4).eval();
    weights = eig.eigenvectors() * gain.matrix().asDiagonal() * eig.eigenvectors().transpose();
  }
  const auto precision = scale.cwiseInverse().eval();
  information = precision.asDiagonal() * weights * precision.asDiagonal();
  information = (.5 * information + .5 * information.transpose()).eval();
  return information.allFinite() && information.diagonal().minCoeff() > 0. ? weak : -1;
}

RegistrationResult registerLoop(const Cloud& target, const Cloud& source,
                                const RegistrationOptions& o,
                                const Eigen::Matrix3d* expected_rotation, double max_coarse_angle) {
  RegistrationResult result;
  auto reject = [&](const std::string& reason) {
    result.reason = reason;
    return result;
  };
  if (!validRegistrationOptions(o)) return reject("registration_config");
  if (!usable(target) || !usable(source)) return reject("invalid_cloud");

  try {
    // Keep descriptor matching local to the backend worker. Do not change
    // TBB's global parallelism used by the live odometry frontend.
    const Pose seed = tbb::task_arena(1).execute([&]() {
      kiss_matcher::KISSMatcherConfig config(static_cast<float>(o.kiss_voxel));
      config.num_max_corr_ = 1000;
      kiss_matcher::KISSMatcher matcher(config);
      const auto fit = matcher.estimate(source, target);
      Pose transform = Pose::Identity();
      if (fit.valid) {
        result.coarse_inliers = static_cast<int>(matcher.getNumFinalInliers());
        transform.linear() = fit.rotation;
        transform.translation() = fit.translation;
      }
      return transform;
    });
    if (result.coarse_inliers < o.min_kiss_inliers || !rigid(seed))
      return reject("kiss_inliers");
    result.target_from_source = seed;
    // A half-turn alias in a repetitive tunnel often has excellent overlap.
    // Veto it before constructing the two GICP covariance/KD-tree structures.
    if (expected_rotation &&
        Eigen::AngleAxisd(expected_rotation->transpose() * seed.linear()).angle() > max_coarse_angle)
      return reject("coarse_rotation");

    const auto [dst, dst_tree] = small_gicp::preprocess_points(target, o.voxel_size, 10, 1);
    const auto [src, src_tree] = small_gicp::preprocess_points(source, o.voxel_size, 10, 1);
    if (dst->size() < 32 || src->size() < 32) return reject("sparse_cloud");
    const double radius = 2. * std::max(o.verification_radius, o.kiss_voxel);
    const auto coarse = support(*dst_tree, *src, seed, radius);
    if (coarse.ratio < .7 * o.min_overlap) return reject("coarse_overlap");

    small_gicp::RegistrationSetting settings;
    settings.type = small_gicp::RegistrationSetting::GICP;
    settings.max_correspondence_distance = radius;
    settings.num_threads = 1;
    settings.max_iterations = 40;
    const auto fit = small_gicp::align(*dst, *src, *dst_tree, seed, settings);
    if (!fit.converged || fit.num_inliers < 20 || !rigid(fit.T_target_source) ||
        !std::isfinite(fit.error)) return reject("gicp_convergence");

    const Pose& pose = fit.T_target_source;
    result.target_from_source = pose;
    const auto forward = support(*dst_tree, *src, pose, o.verification_radius);
    const auto reverse = support(*src_tree, *dst, pose.inverse(), o.verification_radius);
    result.inliers = std::min(forward.count, reverse.count);
    result.overlap = std::min(forward.ratio, reverse.ratio);
    if (result.inliers < 20) return reject("gicp_inliers");
    result.rmse = std::sqrt((forward.sum_sq + reverse.sum_sq) / (forward.count + reverse.count));
    if (result.overlap < o.min_overlap) return reject("gicp_overlap");
    if (result.rmse > o.max_rmse) return reject("gicp_rmse");
    result.weak_directions = registrationInformation(fit.H, o, result.information);
    if (result.weak_directions < 0) return reject("invalid_hessian");
    if (result.weak_directions >= 3) return reject("insufficient_geometry");
    result.accepted = true;
    result.reason = "ok";
    return result;
  } catch (const std::invalid_argument&) {
    // ROBIN also rejects empty or non-finite per-keypoint descriptors.
    return reject("invalid_descriptor");
  } catch (const std::runtime_error&) {
    // KISS-Matcher can reject an ill-conditioned descriptor set by exception.
    return reject("registration_error");
  }
}

}  // namespace super_loop
