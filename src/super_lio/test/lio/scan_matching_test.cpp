#include "super_lio/lio/scan_matching.h"
#include <gtest/gtest.h>
#include <limits>
#include <stdexcept>

using namespace BASIC;
using namespace LI2Sup;

namespace {
void check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

TEST(ScanMatching, Deskew) {
  std::vector<DynamicState> states(2);
  auto& first = states.front();
  auto& end = states.back();
  first.time = 1.;
  first.v = V3::UnitX();
  end.time = 2.;
  end.a = V3(0, 2, 0);
  end.p = V3(1, 1, 0);
  end.R = Eigen::AngleAxisf(M_PI / 2., V3::UnitZ()).toRotationMatrix();
  const V3 point(2, 0, 0);
  const float c = std::sqrt(2.f);
  check(deskewPoint(states, 1.5, point).isApprox(V3(c - .75f, .5f - c, 0), 1.e-5f),
        "constant acceleration and rotation");
  check(deskewPoint(states, 2., point) == point && deskewPoint(states, 2.1, point) == point,
        "at and beyond end");
  check(deskewPoint(states, std::numeric_limits<double>::quiet_NaN(), point) == point,
        "invalid beam timestamp");
  check(deskewPoint(states, .99, point).isApprox(V3(-1, -1, 0), 1.e-5f),
        "before first measurement");
  states.resize(1);
  check(deskewPoint(states, .9, point) == point, "single IMU state");
}

TEST(ScanMatching, ProjectedBeamCovariance) {
  constexpr double radial = .02 * .02, angular = .0008 * .0008;
  const V3d ray(20., 0., 0.);
  EXPECT_DOUBLE_EQ(planePrecision(ray, V3d::UnitX(), 0., radial, 0.), 1. / (.001 + radial));
  EXPECT_DOUBLE_EQ(planePrecision(ray, V3d::UnitY(), 0., radial, angular),
                   1. / (.001 + 400. * angular));
  const V3d n = V3d(3., 4., 0.).normalized();
  const V3d u = ray.normalized();
  const M3d covariance = radial * u * u.transpose() +
      ray.squaredNorm() * angular * (M3d::Identity() - u * u.transpose());
  EXPECT_NEAR(planePrecision(ray, -n, 0., radial, angular), 1. / (.001 + n.dot(covariance * n)), 1.e-9);
  EXPECT_LT(planePrecision(2. * ray, n, 0., radial, angular),
            planePrecision(ray, n, 0., radial, angular));
  EXPECT_DOUBLE_EQ(planePrecision(V3d::Zero(), n, 0., radial, angular), 0.);
}

TEST(ScanMatching, Association) {
  const std::array<double, 4> coefficients = {0., 1., 0., -.2};
  const V3 p(-.001, .2, 0.);
  check(!refreshPlane(p, p, .5, true, coefficients), "valid cached plane");
  check(refreshPlane(p, V3(.001, .2, 0.), .5, true, coefficients), "cell crossing at zero");
  check(refreshPlane(p, V3(-.001, .3, 0.), .5, true, coefficients), "stale residual");
  check(!refreshPlane(p, p, .5, false, coefficients), "unmoved missing plane");
  check(refreshPlane(p, V3(-.02, .2, 0.), .5, false, coefficients), "moved missing plane");

  const V3d n = V3d::UnitX();
  check(planePrecision(n, n, .02) == 1000., "normal incidence");
  check(planePrecision(V3d::UnitY(), n, 0.) == 1000., "disabled weighting");
  const double diagonal = planePrecision(V3d(1., 1., 0.), -n, .02);
  check(std::abs(diagonal - 1. / .0014) < 1.e-7, "45-degree footprint");
  check(planePrecision(V3d::UnitY(), n, .02) == 40., "side wall minimum");
  check(planePrecision(V3d::Zero(), n, .02) == 0., "zero ray");
}
}  // namespace
