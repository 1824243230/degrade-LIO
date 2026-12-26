#include "super_lio/lio/corridor_pose.h"

#include <cmath>
#include <gtest/gtest.h>
#include <limits>
#include <stdexcept>

namespace {
using Field = LI2Sup::CorridorPoseField;
using Pose = Eigen::Isometry3d;
using Vec = Eigen::Vector3d;

void check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

Pose alongX(double distance) {
  Pose pose = Pose::Identity();
  pose.translation().x() = distance;
  return pose;
}

TEST(CorridorPose, Weights) {
  Field field;
  Pose out;
  check(field.update(alongX(0), alongX(0), out), "initial observation rejected");
  for (int i = 0; i < 12; ++i) {
    // A coincident observation has history weight 1 and current weight 1/8.
    check(field.update(alongX(0), alongX(1.8), out), "stationary observation rejected");
    check(out.isApprox(alongX(.2)), "stationary observations changed the history");
  }

  // The new observation is exactly at the sampling boundary. Subsequent
  // estimates must use the measured 1 m shift with its original confidence.
  check(field.update(alongX(.5), alongX(1.5), out), "second observation rejected");
  check(field.update(alongX(.5), alongX(.5), out), "second observation query failed");
  const double first = std::exp(-.25 / 32.);
  const double second = std::pow(1. + first, -3.);
  const double current = std::pow(2. + first, -3.);
  check(out.isApprox(alongX(.5 + second / (first + second + current))),
        "stored a smoothed observation or lost its density weight");
  field.reset();
  check(field.update(alongX(.5), alongX(.5), out) && out.isApprox(alongX(.5)),
        "reset kept stale corrections");
}

TEST(CorridorPose, Transport) {
  Field field;
  Pose basis = alongX(-2.);
  basis.rotate(Eigen::AngleAxisd(.48, Vec(2., 1., 3.).normalized()));
  for (int i = 0; i < 180; ++i) {
    const double angle = .073 * i;
    Pose raw = Pose::Identity();
    raw.translate(Vec(6. * std::cos(angle), 6. * std::sin(angle), .012 * i));
    raw.rotate(Eigen::AngleAxisd(angle, Vec::UnitZ()));
    Pose estimate = basis * raw;
    check(field.update(raw, estimate, estimate), "in-place query failed");
    check(estimate.isApprox(basis * raw, 1e-11), "constant frame correction caused lag");
  }
}

TEST(CorridorPose, Consistency) {
  Field field;
  Pose out;
  check(field.update(alongX(0), alongX(0), out), "initial observation rejected");
  // At three quarters of the squared positional gate the cubic factor is 1/2.
  const double offset = std::sqrt(12.);
  check(field.update(alongX(0), alongX(offset), out), "boundary query failed");
  check(out.isApprox(alongX(offset / (1. + .5 * std::pow(1.5, 3.)))), "incorrect taper");
  check(field.update(alongX(0), alongX(-4.), out) && out.isApprox(alongX(-4.)),
        "incompatible translation accepted");
  Pose heading = alongX(.7);
  heading.rotate(Eigen::AngleAxisd(-.24, Vec::UnitY()));
  check(field.update(alongX(0), heading, out) && out.isApprox(heading),
        "incompatible heading accepted");
  check(field.update(alongX(12), alongX(13), out) && out.isApprox(alongX(13)),
        "out-of-range observation influenced estimate");
}

TEST(CorridorPose, GatesHistoryAgainstPredictedPosition) {
  Field field;
  Pose out;
  ASSERT_TRUE(field.update(alongX(0), alongX(0), out));
  // The inertial estimate has drifted beyond the 4 m gate on the return
  // pass. A consistent prediction keeps the original anchor in the fit.
  const Vec predicted(0., 0., 0.);
  ASSERT_TRUE(field.update(alongX(0), alongX(4.5), out, predicted));
  EXPECT_TRUE(out.isApprox(alongX(.5)));
  // A prediction inconsistent with the anchor must still reject it.
  const Vec distant(4., 0., 0.);
  ASSERT_TRUE(field.update(alongX(0), alongX(.5), out, distant));
  EXPECT_TRUE(out.isApprox(alongX(.5)));
  const Vec invalid(std::numeric_limits<double>::quiet_NaN(), 0., 0.);
  EXPECT_FALSE(field.update(alongX(0), alongX(2.), out, invalid));
  EXPECT_TRUE(out.isApprox(alongX(.5)));

  // An outlier on a new stretch must not become a future anchor.
  field.reset();
  ASSERT_TRUE(field.update(alongX(0), alongX(4.5), out, predicted));
  ASSERT_TRUE(field.update(alongX(0), alongX(5.), out, distant));
  EXPECT_TRUE(out.isApprox(alongX(5.)));
}

TEST(CorridorPose, InputAndHistory) {
  Field field;
  Pose out = alongX(-7.);
  Pose invalid = Pose::Identity();
  invalid.linear()(2, 2) = -1.;
  check(!field.update(invalid, alongX(0), out), "reflection accepted");
  invalid = Pose::Identity();
  invalid.matrix()(3, 1) = .2;
  check(!field.update(alongX(0), invalid, out), "non-rigid transform accepted");
  invalid = alongX(std::numeric_limits<double>::infinity());
  check(!field.update(invalid, alongX(0), out), "infinite position accepted");
  check(out.isApprox(alongX(-7.)), "failed update changed output");

  for (int i = 0; i <= 4096; ++i) {
    const Pose p = alongX(16. * i);
    check(field.update(p, p, out), "failed to store observation");
  }
  check(field.update(alongX(0), alongX(2), out) && out.isApprox(alongX(2)),
        "oldest observation not evicted");
}
}  // namespace
