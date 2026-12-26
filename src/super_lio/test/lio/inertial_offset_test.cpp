#include "super_lio/lio/inertial_offset.h"

#include <cmath>
#include <deque>
#include <gtest/gtest.h>
#include <limits>
#include <stdexcept>

namespace {
using Vec = Eigen::Vector3d;
using Pose = Eigen::Isometry3d;
using LI2Sup::InertialOffset;

template <class T>
struct Sample {
  double secs;
  Eigen::Matrix<T, 3, 1> acc;
};
using Batch = std::deque<Sample<float>>;

void require(bool value, const char* description) {
  if (!value) throw std::runtime_error(description);
}

TEST(InertialOffset, AcceleratingTurn) {
  InertialOffset estimator;
  constexpr double g = 9.80665, scale = 1.7;
  const Vec acceleration(.7, .1, -.05), velocity(1., .6, .2);
  const auto rotation = [](double t) {
    return (Eigen::AngleAxisd(.4 * t, Vec::UnitZ()) *
            Eigen::AngleAxisd(.25, Vec::UnitX())).toRotationMatrix();
  };
  const auto bias = [](double t) { return Vec(.02 * t, .03, -.01); };
  for (int k = 0; k < 120; ++k) {
    const double t = .1 * k;
    std::deque<Sample<double>> imu;
    for (int j = 9; j >= 0; --j) {
      const double s = t - .01 * j;
      const Vec force = rotation(s).transpose() * (acceleration + g * Vec::UnitZ());
      imu.push_back({s, (force + bias(s)) / scale});
    }
    Pose headed = Pose::Identity(), out;
    headed.linear() = rotation(t);
    headed.translation() = velocity * t + .5 * t * t * acceleration;
    require(estimator.update(t, headed, bias(t), imu, g, scale, 2., out), "accelerating turn");
    require(out.isApprox(headed, 1e-10), "consistent motion generated spurious offset");
  }
}

// No synthetic scan-end sample. The last raw IMU is 4 ms before scan end.
Batch batch(double t) {
  Batch readings;
  for (int i = 9; i >= 0; --i) readings.push_back({t - .004 - .01 * i, {0.f, 0.f, 10.f}});
  return readings;
}

void speedStep(double change, double tau) {
  InertialOffset estimator;
  const Vec direction = Vec(-4., 3., 0.).normalized();
  constexpr double dt = .1, cruise = 1.;
  const double speed = cruise + change;
  const double retention = std::exp(-dt / tau);
  const double response = 1. - std::exp(-.5 * dt * speed * speed / (speed * speed + .25));
  double distance = 0., offset = 0.;
  Pose pose = Pose::Identity(), out;
  for (int k = 0; k <= 200; ++k) {
    const double t = 1234. + dt * k;
    if (k == 1) distance += cruise * dt;
    if (k >= 2 && k <= 160) {
      distance += speed * dt;
      // Closed form of the two cascaded filters for a single velocity jump.
      const int n = k - 1;
      const double moment = speed * speed + (cruise * cruise - speed * speed) *
                            std::pow(retention, .5 * n);
      const double band = -change * n * (1. - retention) * std::pow(retention, n);
      const double d = -tau * band * moment / (moment + .25);
      const double attenuated = d * d * d / (d * d + .0009 * std::pow(tau, 4));
      offset += response * (std::clamp(attenuated, -3., 3.) - offset);
    }
    pose.translation() = distance * direction;
    require(estimator.update(t, pose, Vec::Zero(), batch(t), 10., 1., tau, out), "speed step");
    require((out.translation() - pose.translation() - offset * direction).norm() < 1e-9,
            "step response, axis projection or stationary freeze");
    require(out.linear() == pose.linear() && std::abs(offset) <= 3., "bounded translation only");
  }
  estimator.reset();
  require(estimator.update(1., pose, Vec::Zero(), batch(1.), 10., 1., tau, out) && out.isApprox(pose),
          "reset must release old time and correction");
}

TEST(InertialOffset, RejectWithoutMutation) {
  InertialOffset observer;
  Pose pose = Pose::Identity(), out;
  auto update = [&](double stamp, const Batch& data, double scale = 1., double tau = 5.) {
    return observer.update(stamp, pose, Vec::Zero(), data, 10., scale, tau, out);
  };
  require(update(0., batch(0.)), "start");
  pose.translation().y() = .1;
  require(update(.1, batch(.1)), "first interval");
  auto control = observer;
  pose.translation().y() = .4;
  out.translation().x() = -42.;
  const Pose sentinel = out;
  const Batch good = batch(.2);
  require(!update(.2, {}) && !update(.1, good) && !update(.2, batch(.3)), "timestamps");
  require(!update(.2, good, 0.) && !update(.2, good, 1., -1.), "invalid parameters");
  Batch bad = good;
  bad[1].secs = bad[0].secs;
  require(!update(.2, bad), "duplicate");
  bad = good;
  bad.erase(bad.begin() + 2, bad.begin() + 4);
  require(!update(.2, bad), "IMU gap");
  bad = good;
  bad[3].acc.y() = std::numeric_limits<float>::quiet_NaN();
  require(!update(.2, bad), "NaN");
  pose.linear()(0, 0) = -1.;
  require(!update(.2, good) && out.matrix() == sentinel.matrix(), "rejection changed output");
  pose.linear().setIdentity();
  Pose expected;
  require(control.update(.2, pose, Vec::Zero(), good, 10., 1., 5., expected) &&
          update(.2, good) && out.matrix() == expected.matrix(), "rejection changed state");
}

TEST(InertialOffset, IncreaseSpeed) { speedStep(.8, 11.); }
TEST(InertialOffset, DecreaseSpeed) { speedStep(-.7, 3.); }
TEST(InertialOffset, LargeStep) { speedStep(6., 5.); }

TEST(InertialOffset, InclusiveScanGapAtEpochTime) {
  InertialOffset estimator;
  constexpr double t = 1700000000.;
  const Pose pose = Pose::Identity();
  Pose out;
  ASSERT_TRUE(estimator.update(t, pose, Vec::Zero(), batch(t), 10., 1., 5., out));
  Batch readings = batch(t + .1);
  for (const auto& sample : batch(t + .2)) readings.push_back(sample);
  EXPECT_FALSE(estimator.update(t + .20001, pose, Vec::Zero(), readings, 10., 1., 5., out));
  EXPECT_TRUE(estimator.update(t + .2, pose, Vec::Zero(), readings, 10., 1., 5., out));
}

TEST(InertialOffset, RobustIncrementIsStoredInTheFilter) {
  InertialOffset filtered, original;
  Pose pose = Pose::Identity(), limited, unrestricted;
  const Vec axis = Vec(1., -2., 3.).normalized();
  Vec previous = Vec::Zero(), previous_original = Vec::Zero();
  constexpr double radius = .004;
  bool constrained = false;
  for (int i = 0; i <= 60; ++i) {
    const double time = .1 * i;
    if (i) pose.translation() += axis * (i == 1 ? .1 : .7);
    ASSERT_TRUE(original.update(time, pose, Vec::Zero(), batch(time), 10., 1., 5., unrestricted));
    const double limit = i == 40 ? 0. : radius;
    ASSERT_TRUE(filtered.update(time, pose, Vec::Zero(), batch(time), 10., 1., 5., limited, limit));
    const Vec offset = limited.translation() - pose.translation();
    const Vec unbounded = unrestricted.translation() - pose.translation();
    // Reconstruct the original low-pass target, then start at the bounded
    // state. A publishing-only clamp would instead use previous_original.
    const double decay = std::exp(-.05 * 49. / 49.25);
    const Vec delta = unbounded - decay * previous_original - (1. - decay) * previous;
    const Vec expected = previous + limit * delta / std::hypot(limit, delta.norm());
    EXPECT_LT((offset - expected).norm(), 1e-10);
    EXPECT_LE((offset - previous).norm(), limit + 1e-12);
    constrained |= delta.norm() > 10. * radius;
    previous = offset;
    previous_original = unbounded;
  }
  EXPECT_TRUE(constrained);
  EXPECT_FALSE(filtered.update(6.1, pose, Vec::Zero(), batch(6.1), 10., 1., 5., limited, -.1));
  EXPECT_FALSE(filtered.update(6.1, pose, Vec::Zero(), batch(6.1), 10., 1., 5., limited,
                               std::numeric_limits<double>::quiet_NaN()));
}

}  // namespace
