#include "super_lio/lio/corridor_odometry.h"

#include <cmath>
#include <optional>
#include <stdexcept>

namespace LI2Sup {

void CorridorOdometry::initialize(const BASIC::V3& gyro_bias, double gravity, double acc_scale,
                                  double tau, double max_correction_per_meter) {
  if (!gyro_bias.allFinite() || !(gravity > 0. && acc_scale > 0. && tau > 0.) ||
      !std::isfinite(gravity + acc_scale + tau))
    throw std::invalid_argument("Invalid IMU calibration for corridor odometry");
  if (!(max_correction_per_meter >= 0. && max_correction_per_meter < 1.))
    throw std::invalid_argument("Expected max_correction_per_meter in [0, 1)");
  *this = CorridorOdometry{};
  // The stationary startup already provided one accepted bias estimate.
  heading_.bias_ = gyro_bias.cast<double>();
  gravity_ = gravity;
  acc_scale_ = acc_scale;
  tau_ = tau;
  max_correction_per_meter_ = max_correction_per_meter;
}

void CorridorOdometry::Window::sample(const Vec& w, const Vec& a) {
  ++count;
  gyro += w;
  acc += a;
  gyro_sq += w.cwiseProduct(w);
  acc_sq += a.cwiseProduct(a);
}

bool CorridorOdometry::Window::quiet() const {
  // Half-second windows for the 200 Hz Epson IMU. Thresholds are per axis.
  return count >= 90 && gyro.norm() < .002 * count &&
      (gyro_sq / count - (gyro / count).cwiseAbs2()).maxCoeff() < .004 * .004 &&
      (acc_sq / count - (acc / count).cwiseAbs2()).maxCoeff() < .05 * .05;
}

void CorridorOdometry::Heading::accumulateBias(const IMUData& sample) {
  if (sample.secs >= window_end_) {
    if (window_.quiet()) bias_ += (window_.gyro / window_.count - bias_) / ++bias_windows_;
    window_ = Window{};
    window_end_ += .5;
  }
  window_.sample(sample.gyr.cast<double>(), sample.acc.cast<double>());
}

CorridorOdometry::Pose CorridorOdometry::Heading::advance(
    const Pose& local, double t, const std::deque<IMUData>& imu) {
  // Integrate both the measured vertical angular rate and its sensitivity
  // to the three bias components. Later quiet windows can refine past drift.
  const auto rate = [](const Eigen::Matrix3d& rotation, const IMUData& sample) {
    Rate r;
    r.tail<3>() = rotation.row(2).transpose();
    r[0] = r.tail<3>().dot(sample.gyr.cast<double>());
    return r;
  };
  if (!pose_time_) {
    window_end_ = t + .5;
    rate_time_ = t;
    rate_ = rate(local.linear(), imu.back());
    position_ = local.translation();
    return local;
  }
  const double dt = t - *pose_time_;
  const Eigen::Quaterniond start(last_pose_.linear()), finish(local.linear());
  for (const auto& sample : imu) {
    accumulateBias(sample);
    const double fraction = (sample.secs - *pose_time_) / dt;
    const Rate current = rate(start.slerp(fraction, finish).toRotationMatrix(), sample);
    accumulated_ += (sample.secs - rate_time_) * .5 * (rate_ + current);
    rate_time_ = sample.secs;
    rate_ = current;
  }
  // Extrapolate only to this output timestamp. The next trapezoid starts at
  // the real sample, so the fractional interval is never counted twice.
  const Rate integral = accumulated_ + (t - rate_time_) * rate_;
  const Eigen::AngleAxisd change(finish * start.conjugate());
  heading_change_ += change.angle() * change.axis().z();
  const double target = integral[0] - bias_.dot(integral.tail<3>()) - heading_change_;
  const double previous = correction_;
  correction_ += (1. - std::exp(-dt)) * (target - previous);
  const Eigen::AngleAxisd midpoint(.5 * (previous + correction_), Vec::UnitZ());
  position_ += midpoint * (local.translation() - last_pose_.translation());
  Pose result = Pose::Identity();
  result.linear() = Eigen::AngleAxisd(correction_, Vec::UnitZ()) * local.linear();
  result.translation() = position_;
  return result;
}

bool CorridorOdometry::update(const SysState& local, const std::deque<IMUData>& imu, NavState& output) {
  const double t = local.timestamp;
  if (!offset_.validBatch(t, imu) || !local.p.allFinite() || !local.v.allFinite() ||
      !local.ba.allFinite() || !local.R.R_.isUnitary(1.e-2f) || local.R.R_.determinant() <= 0.f ||
      !(tau_ > 0.)) return false;
  for (const auto& sample : imu)
    if (!sample.gyr.allFinite()) return false;

  Pose raw = Pose::Identity(), inertial, corrected;
  raw.linear() = Eigen::Quaterniond(local.R.R_.cast<double>()).normalized().toRotationMatrix();
  raw.translation() = local.p.cast<double>();
  // A failed displacement estimate must not integrate the same gyro or
  // translation twice on retry. Stage only the two fixed-size filters.
  auto next_heading = heading_;
  auto next_offset = offset_;
  const Pose headed = next_heading.advance(raw, t, imu);
  std::optional<double> max_step;
  std::optional<Vec> prediction;
  if (max_correction_per_meter_ > 0. && heading_.pose_time_) {
    max_step = max_correction_per_meter_ * (raw.translation() - heading_.last_pose_.translation()).norm();
    prediction = headed.translation() + last_field_offset_;
  }
  if (!next_offset.update(t, headed, local.ba.cast<double>(), imu, gravity_, acc_scale_, tau_,
                          inertial, max_step) ||
      !field_.update(raw, inertial, corrected, prediction)) return false;

  if (max_step) {
    // Revisiting a place can change the spatial weights abruptly. Project
    // the least-squares solution onto a ball around the previous offset.
    // The centre moves with the full heading-corrected odometry increment.
    const Vec delta = corrected.translation() - *prediction;
    const double length = delta.norm();
    if (length > *max_step)
      last_field_offset_ += (*max_step / length) * delta;
    else
      last_field_offset_ = corrected.translation() - headed.translation();
    corrected.translation() = headed.translation() + last_field_offset_;
  }

  const Pose transform = corrected * raw.inverse();
  world_from_local_ = BASIC::SE3(BASIC::M3(transform.linear().cast<float>()),
                                 BASIC::V3(transform.translation().cast<float>()));
  output = NavState(t, BASIC::SO3(corrected.linear().cast<float>()),
                    corrected.translation().cast<float>(), world_from_local_.R_ * local.v);
  next_heading.last_pose_ = raw;
  next_heading.pose_time_ = t;
  heading_ = next_heading;
  offset_ = next_offset;
  return true;
}

}  // namespace LI2Sup
