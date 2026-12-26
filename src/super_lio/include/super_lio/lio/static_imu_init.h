#pragma once

#include <Eigen/Core>

#include <cmath>
#include <cstddef>
#include <deque>
#include <stdexcept>

namespace LI2Sup {

// Stationary startup from yh_livo's ImuProcess::IMU_init. Evaluate at the
// end of each synchronized IMU batch so the estimate matches the KF timestamp.
class StaticImuInit {
 public:
  StaticImuInit() { configure(); }

  void configure(double duration = 1.0, double gyro_max = 0.05, double acc_std = 0.10,
                 double gravity_norm = 9.81, int min_samples = 30) {
    const auto positive = [](double x) { return std::isfinite(x) && x > 0.; };
    if (!positive(duration) || !positive(gyro_max) || !positive(acc_std) ||
        !positive(gravity_norm) || min_samples < 2 || min_samples > kMaxSamples) {
      throw std::invalid_argument("Invalid stationary IMU initialization thresholds");
    }
    duration_ = duration;
    gyro_max_ = gyro_max;
    acc_std_ = acc_std;
    gravity_norm_ = gravity_norm;
    min_samples_ = min_samples;
    reset();
  }

  void reset() { window_.clear(); }

  // Input uses IMUData fields secs (s), gyr (rad/s), acc (m/s²). Return
  // unscaled means for SuperLIO's existing gravity alignment and bias setup.
  template <typename Batch, typename Vector>
  bool update(const Batch& batch, Vector& mean_gyro, Vector& mean_acc) {
    if (batch.empty()) return false;
    for (const auto& imu : batch) {
      if (!std::isfinite(imu.secs) || !imu.gyr.allFinite() || !imu.acc.allFinite()) {
        reset();
        return false;
      }
      const double lower = imu.secs - duration_;
      if (!window_.empty()) {
        const double last = window_.back().secs;
        if (imu.secs == last) continue;
        if (imu.secs < last || last < lower) reset();  // clock reset or gap
      }
      window_.push_back({imu.secs, imu.gyr.template cast<double>(), imu.acc.template cast<double>()});
      // Keep the sample at or immediately before the lower time boundary.
      while (window_.size() > 1 && window_[1].secs <= lower) window_.pop_front();
      if (window_.size() > kMaxSamples) window_.pop_front();
    }
    if (window_.size() < min_samples_ || window_.front().secs > window_.back().secs - duration_) {
      return false;
    }

    Eigen::Vector3d gyro = Eigen::Vector3d::Zero();
    Eigen::Vector3d acc = Eigen::Vector3d::Zero();
    for (const auto& sample : window_) {
      if (sample.gyr.norm() > gyro_max_) return false;
      gyro += sample.gyr;
      acc += sample.acc;
    }
    const double count = static_cast<double>(window_.size());
    gyro /= count;
    acc /= count;
    const double norm = acc.norm();
    if (!gyro.allFinite() || !std::isfinite(norm) || norm < 1e-6 ||
        std::abs(norm - gravity_norm_) > 0.5) {
      return false;
    }
    double variance = 0.;
    for (const auto& sample : window_) variance += (sample.acc - acc).squaredNorm();
    if (!std::isfinite(variance) || std::sqrt(variance / count) > acc_std_) return false;

    mean_gyro = gyro.cast<typename Vector::Scalar>();
    mean_acc = acc.cast<typename Vector::Scalar>();
    reset();
    return true;
  }

 private:
  struct Sample {
    double secs;
    Eigen::Vector3d gyr;
    Eigen::Vector3d acc;
  };
  static constexpr int kMaxSamples = 10000;
  double duration_, gyro_max_, acc_std_, gravity_norm_;
  std::size_t min_samples_;
  std::deque<Sample> window_;
};

}  // namespace LI2Sup
