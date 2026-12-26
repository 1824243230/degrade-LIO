#pragma once

#include <Eigen/Eigenvalues>
#include <Eigen/Geometry>
#include <algorithm>
#include <cmath>
#include <optional>

namespace LI2Sup {

// Causal displacement correction along the dominant direction of travel.
// Input poses are gravity aligned with corrected heading. Keep the output
// separate from the local ESKF and its scan matching map.
class InertialOffset {
  using Vec = Eigen::Vector3d;
  using Pose = Eigen::Isometry3d;

  struct Frame {
    double time, last_reading;
    Pose pose;
    Vec bias, raw_acceleration;
  };
  struct Motion {
    Vec end_velocity = Vec::Zero();
    Vec velocity_error = Vec::Zero();
    Eigen::Matrix3d second_moment = Eigen::Matrix3d::Zero();
    Vec correction = Vec::Zero();
  };

public:
  void reset() {
    frame_.reset();
    motion_.reset();
  }

  // Heading and displacement must agree on the interval even when a scan
  // ends between two readings. Compare to the previous real IMU timestamp.
  template <typename Batch>
  bool validBatch(double t, const Batch& imu) const {
    if (imu.empty() || !std::isfinite(t)) return false;
    // Epoch timestamps lose sub-microsecond precision in double seconds.
    constexpr double tolerance = 1.e-6;
    if (frame_ && (t <= frame_->time || t - frame_->time > .2 + tolerance ||
                   imu.front().secs <= frame_->time)) return false;

    constexpr double gap_limit = .02 + tolerance;
    std::optional<double> previous_stamp;
    if (frame_) previous_stamp = frame_->last_reading;
    for (const auto& reading : imu) {
      if (!std::isfinite(reading.secs) || reading.secs > t || !reading.acc.allFinite())
        return false;
      if (previous_stamp && (reading.secs <= *previous_stamp ||
                             reading.secs - *previous_stamp > gap_limit)) return false;
      previous_stamp = reading.secs;
    }
    return t - imu.back().secs <= gap_limit;
  }

  // Supply only the raw readings in (previous scan end, t]. scale converts
  // raw acceleration to m/s^2 before subtracting the accelerometer bias.
  template <typename Batch>
  bool update(double t, const Pose& headed, const Vec& bias, const Batch& imu,
              double gravity, double scale, double tau, Pose& out,
              std::optional<double> max_step = std::nullopt) {
    if (!validBatch(t, imu) || !bias.allFinite() || !validPose(headed) ||
        !positive(gravity) || !positive(scale) || !positive(tau)) return false;
    if (max_step && (!std::isfinite(*max_step) || *max_step < 0.)) return false;

    const Frame current{t, imu.back().secs, headed, bias, imu.back().acc.template cast<double>()};
    Pose result = headed;
    if (frame_) {
      Motion next;
      if (!estimate(current, imu, gravity, scale, tau, next)) return false;
      if (motion_ && max_step) {
        // Pseudo-Huber influence on the vector increment. Feed the bounded
        // correction back into the filter before storing a spatial anchor.
        const Vec& previous = motion_->correction;
        const Vec change = next.correction - previous;
        const double gain = *max_step > 0. ? *max_step / std::hypot(*max_step, change.norm()) : 0.;
        next.correction = previous + gain * change;
      }
      result.translation() += next.correction;
      if (!result.translation().allFinite()) return false;
      motion_ = next;
    }
    frame_ = current;
    out = result;
    return true;
  }

private:
  static bool positive(double x) { return x > 0. && std::isfinite(x); }

  static bool validPose(const Pose& pose) {
    return pose.matrix().allFinite() && pose.linear().determinant() > 0. &&
           pose.linear().isUnitary(1e-6) &&
           pose.matrix().row(3).isApprox(Eigen::RowVector4d(0., 0., 0., 1.), 1e-9);
  }

  template <typename Batch>
  bool estimate(const Frame& current, const Batch& imu, double gravity, double scale,
                double tau, Motion& next) const {
    const Frame& start = *frame_;
    const double dt = current.time - start.time;
    const Vec speed = (current.pose.translation() - start.pose.translation()) / dt;
    if (!std::isfinite(speed.squaredNorm())) return false;

    // The measured displacement gives mean velocity. An impulse at fraction u
    // of this interval contributes (1-u) of its velocity increment to the mean.
    // Subtract that contribution to infer starting velocity and add the
    // remaining u fraction to infer ending velocity.
    Vec initial = speed, terminal = speed;
    const Eigen::Quaterniond q0(start.pose.linear()), q1(current.pose.linear());
    const auto worldAcceleration = [&](double u, const Vec& raw) -> Vec {
      const Vec force = raw * scale - ((1. - u) * start.bias + u * current.bias);
      Vec world = q0.slerp(u, q1) * force;
      world.z() -= gravity;
      return world;
    };
    Vec previous = worldAcceleration(0., start.raw_acceleration);
    double elapsed = 0.;
    const auto step = [&](double time, const Vec& raw) {
      const double end = time - start.time;
      const Vec acceleration = worldAcceleration(end / dt, raw);
      const Vec impulse = (acceleration + previous) * (.5 * (end - elapsed));
      const double u = .5 * (elapsed + end) / dt;
      initial -= (1. - u) * impulse;
      terminal += u * impulse;
      elapsed = end;
      previous = acceleration;
    };
    for (const auto& reading : imu)
      step(reading.secs, reading.acc.template cast<double>());
    if (current.last_reading < current.time)
      step(current.time, current.raw_acceleration);  // No future IMU lookahead.
    if (!initial.allFinite() || !terminal.allFinite()) return false;
    next.end_velocity = terminal;
    next.second_moment = speed * speed.transpose();
    if (!motion_) return true;

    // Compare two estimates of velocity at the common scan boundary. The
    // inferred terminal velocity carries the remaining mismatch forward,
    // cancelling the unknown initial platform velocity.
    const double decay = std::exp(-dt / tau);
    const Vec error = decay * (motion_->end_velocity - initial);
    next.end_velocity += error;
    next.velocity_error = decay * motion_->velocity_error - std::expm1(-dt / tau) * error;
    const double history = std::exp(-.5 * dt / tau);
    next.second_moment = history * motion_->second_moment + (1. - history) * next.second_moment;
    if (!next.end_velocity.allFinite() || !next.velocity_error.allFinite() ||
        !next.second_moment.allFinite()) return false;
    return correct(speed.squaredNorm(), dt, tau, next);
  }

  bool correct(double speed2, double dt, double tau, Motion& next) const {
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> axes(next.second_moment);
    if (axes.info() != Eigen::Success || !axes.eigenvalues().allFinite()) return false;
    const Vec travel = axes.eigenvectors().col(2);
    const auto& variance = axes.eigenvalues();
    constexpr double speed_floor2 = .25;  // (0.5 m/s)^2
    const double confidence = (variance.z() - variance.y()) / (variance.z() + speed_floor2);
    const double displacement = -tau * travel.dot(next.velocity_error) * confidence;
    // Attitude and bias errors may account for up to 0.03 m/s^2 of the
    // apparent acceleration. Suppress weak corrections, then bound at 3 m.
    const double noise = .03 * tau * tau;
    if (!std::isfinite(displacement) || !std::isfinite(noise)) return false;
    const double ratio = displacement == 0. ? 0. : displacement / std::hypot(noise, displacement);
    const Vec target = travel * std::clamp(displacement * ratio * ratio, -3., 3.);
    const double fraction = -std::expm1(-.5 * dt * speed2 / (speed2 + speed_floor2));
    next.correction = (1. - fraction) * motion_->correction + fraction * target;
    return next.correction.allFinite();
  }

  std::optional<Frame> frame_;
  std::optional<Motion> motion_;
};

}  // namespace LI2Sup
