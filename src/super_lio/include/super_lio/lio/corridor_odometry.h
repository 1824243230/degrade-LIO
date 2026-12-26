#pragma once

#include "super_lio/common/ds.h"
#include "super_lio/lio/corridor_pose.h"
#include "super_lio/lio/inertial_offset.h"

#include <optional>

namespace LI2Sup {

// The local scan matcher stays in its own frame. This estimator changes the
// world frame of the output only, without adding a correlated ESKF observation.
class CorridorOdometry {
 public:
  void initialize(const BASIC::V3& gyro_bias, double gravity, double acc_scale, double tau,
                  double max_correction_per_meter = 0.);
  bool update(const SysState& local, const std::deque<IMUData>& imu, NavState& output);
  const BASIC::SE3& worldFromLocal() const { return world_from_local_; }

 private:
  using Pose = Eigen::Isometry3d;
  using Vec = Eigen::Vector3d;
  using Rate = Eigen::Vector4d;
  struct Window {
    int count = 0;
    Vec gyro = Vec::Zero(), acc = Vec::Zero(), gyro_sq = Vec::Zero(), acc_sq = Vec::Zero();
    void sample(const Vec& w, const Vec& a);
    bool quiet() const;
  };
  struct Heading {
    int bias_windows_ = 1;
    Vec bias_ = Vec::Zero();
    Window window_;
    double window_end_ = 0.;
    Pose last_pose_ = Pose::Identity();
    std::optional<double> pose_time_;
    double rate_time_ = 0.;
    Rate rate_ = Rate::Zero(), accumulated_ = Rate::Zero();
    double heading_change_ = 0., correction_ = 0.;
    Vec position_ = Vec::Zero();
    void accumulateBias(const IMUData& sample);
    Pose advance(const Pose& local, double t, const std::deque<IMUData>& imu);
  };

  double gravity_ = 0., acc_scale_ = 0., tau_ = 0.;
  Heading heading_;
  double max_correction_per_meter_ = 0.;
  Vec last_field_offset_ = Vec::Zero();
  InertialOffset offset_;
  CorridorPoseField field_;
  BASIC::SE3 world_from_local_;
};

}  // namespace LI2Sup
