#pragma once

#include <string>
#include "super_lio/loop/types.h"

namespace super_loop {

struct RegistrationOptions {
  double voxel_size = 0.20;      // GICP sampling, metres
  double kiss_voxel = 0.35;      // coarse feature sampling, metres
  int min_kiss_inliers = 6;
  double min_overlap = 0.45;     // minimum of both directional overlap ratios
  double max_rmse = 0.16;        // metres, pooled inliers in both directions
  double verification_radius = 0.35;
  double weak_ratio = 0.01;
  double sigma_translation = 0.08;  // metres, lower bound for a strong mode
  double sigma_rotation = 0.02;     // radians
  bool adaptive = true;
};

struct RegistrationResult {
  bool accepted = false;
  std::string reason;
  Pose target_from_source = Pose::Identity();
  Matrix6 information = Matrix6::Identity();
  int coarse_inliers = 0;
  int inliers = 0;
  int weak_directions = 0;
  double overlap = 0.0;
  double rmse = 0.0;
};

bool validRegistrationOptions(const RegistrationOptions& options);

// GICP and Pose3::between both use right perturbations [rotation, translation].
// Return a bounded information matrix and the number of weak modes, or -1 on failure.
int registrationInformation(const Matrix6& hessian, const RegistrationOptions& options,
                            Matrix6& information);

// The optional relative rotation is a veto only, never an alignment seed.
RegistrationResult registerLoop(const Cloud& target, const Cloud& source,
                                const RegistrationOptions& options,
                                const Eigen::Matrix3d* expected_rotation = nullptr,
                                double max_coarse_angle = 3.141592653589793);

}  // namespace super_loop
