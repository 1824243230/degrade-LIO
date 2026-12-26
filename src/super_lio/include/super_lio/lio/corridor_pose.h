#pragma once

#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <optional>
#include <vector>

namespace LI2Sup {

// Spatial regression of the translation correction. Each sample stores the
// inertial pose in coordinates centred on the corresponding raw position.
class CorridorPoseField {
public:
  void reset() {
    history_.clear();
    write_ = 0;
  }

  bool update(const Eigen::Isometry3d& raw, const Eigen::Isometry3d& inertial,
              Eigen::Isometry3d& out,
              const std::optional<Eigen::Vector3d>& prediction = std::nullopt) {
    if (!rigid(raw) || !rigid(inertial) || (prediction && !prediction->allFinite())) return false;
    Sample current;
    current.origin = raw.translation();
    current.target = inertial.translation();
    current.basis = inertial.linear() * raw.linear().transpose();
    // Gate historical anchors against the last output propagated by local
    // motion. Inertial drift alone should not invalidate a consistent revisit.
    // Keep the actual inertial measurement in the least-squares residual.
    const Eigen::Vector3d gate_offset = current.target - prediction.value_or(current.target);

    // Accumulate differences relative to this estimate, so a constant rigid
    // frame change has zero innovation even along a turning trajectory.
    Eigen::Vector3d innovation = Eigen::Vector3d::Zero();
    double support = 0.;
    double density = 1.;  // Includes the current observation.
    for (const Sample& sample : history_) {
      const Eigen::Vector3d displacement = current.origin - sample.origin;
      const double range2 = displacement.squaredNorm();
      if (range2 >= kRadius2) continue;
      const double rotation2 = (sample.basis - current.basis).squaredNorm();
      if (rotation2 >= kRotation2) continue;
      const Eigen::Vector3d residual =
          sample.basis * displacement + (sample.target - current.target);
      const double error2 = (residual + gate_offset).squaredNorm();
      if (error2 >= kError2) continue;

      const double proximity = std::exp(-range2 / (2. * kSigma2)) *
                               window(range2 / kRadius2) * window(rotation2 / kRotation2) *
                               window(error2 / kError2);
      density += proximity;
      const double weight = proximity * sample.confidence;
      support += weight;
      innovation += weight * residual;
    }

    // Mapping uses cubic inverse density to limit repeated, correlated IMU
    // observations. Retain the original measurement for future visits.
    current.confidence = 1. / (density * density * density);
    const Eigen::Vector3d position = current.target + innovation / (support + current.confidence);
    if (!position.allFinite()) return false;
    if (gate_offset.squaredNorm() < kError2) record(current);
    out = inertial;
    out.translation() = position;
    return true;
  }

private:
  static constexpr double kSigma2 = 4. * 4.;    // metres squared
  static constexpr double kRadius2 = 9. * kSigma2;
  static constexpr double kError2 = 4. * 4.;
  static constexpr double kRotation2 = .08;     // squared Frobenius distance
  static constexpr double kSpacing2 = .5 * .5;
  static constexpr std::size_t kLimit = 4096;

  struct Sample {
    Eigen::Vector3d origin, target;
    Eigen::Matrix3d basis;
    double confidence;
  };
  std::vector<Sample> history_;
  std::size_t write_ = 0;

  static bool rigid(const Eigen::Isometry3d& pose) {
    const auto& m = pose.matrix();
    return m.allFinite() && m.row(3).isApprox(Eigen::RowVector4d::UnitW(), 1e-9) &&
           pose.linear().determinant() > 0. && pose.linear().isUnitary(1e-6);
  }

  // Smoothstep on the outer half of a squared-distance gate.
  static double window(double ratio) {
    const double u = std::clamp(2. - 2. * ratio, 0., 1.);
    return (3. - 2. * u) * u * u;
  }

  void record(const Sample& sample) {
    if (!history_.empty()) {
      const auto& previous = history_[write_ == 0 ? kLimit - 1 : write_ - 1];
      if ((sample.origin - previous.origin).squaredNorm() < kSpacing2) return;
    }
    if (write_ == history_.size()) history_.push_back(sample);
    else history_[write_] = sample;
    write_ = (write_ + 1) % kLimit;
  }
};

}  // namespace LI2Sup
