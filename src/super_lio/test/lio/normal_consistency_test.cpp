#include "super_lio/lio/normal_consistency.h"

#include <Eigen/Geometry>
#include <gtest/gtest.h>
#include <cmath>
#include <limits>

namespace {
using namespace LI2Sup;
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using Cloud = BASIC::PointCloudType;

void append(Cloud& cloud, float x, float y, float z) {
  BASIC::PointType p;
  p.x = x;
  p.y = y;
  p.z = z;
  cloud.push_back(p);
}

TEST(ScanNormals, SignedCellsAndReset) {
  Cloud cloud;
  for (float x : {0.f, .5f})
    for (float y : {.25f, .5f, .75f}) {
      append(cloud, x - 1.f, y, .25f);
      append(cloud, x, y, .75f);
    }
  append(cloud, std::numeric_limits<float>::quiet_NaN(), .5f, .5f);
  append(cloud, .5f, .5f, std::numeric_limits<float>::infinity());
  ScanNormals normals;
  normals.extract(cloud, 1., .05);
  ASSERT_EQ(normals.planes().size(), 2u);
  EXPECT_LT(normals.planes()[0].center.x() * normals.planes()[1].center.x(), 0.);
  for (const auto& plane : normals.planes()) {
    const Vec center = plane.center.x() < 0 ? Vec(-.75, .5, .25) : Vec(.25, .5, .75);
    EXPECT_TRUE(plane.center.isApprox(center, 1e-10));
    EXPECT_NEAR(std::abs(plane.normal.z()), 1., 1e-10);
    EXPECT_NEAR(plane.precision, 100., 1e-8);
  }
  cloud.clear();
  normals.extract(cloud, 1., .05);
  EXPECT_TRUE(normals.planes().empty());
}

// Symmetric corners give diagonal covariance with known eigenvalues.
Cloud box(float x, float y, float z) {
  Cloud cloud;
  for (int i = 0; i < 8; ++i)
    append(cloud, .5f + (i & 1 ? x : -x), .5f + (i & 2 ? y : -y), .5f + (i & 4 ? z : -z));
  return cloud;
}

TEST(ScanNormals, SpectrumAndSupport) {
  ScanNormals normals;
  normals.extract(box(.25f, .125f, .015625f), 1., .05);
  ASSERT_EQ(normals.planes().size(), 1u);
  const double s = 1. / (16 * 16 + 8 * 8 + 1);
  EXPECT_NEAR(normals.planes()[0].precision, (1. - s) / (s + .01), 1e-6);
  auto sparse = box(.25f, .125f, 0.f);
  sparse.resize(5);
  for (const auto& bad : {sparse, box(.25f, 0.f, 0.f), box(.25f, .015625f, 0.f),
                          box(.375f, .25f, .0625f), box(.125f, .0625f, .03125f)}) {
    normals.extract(bad, 1., .05);
    EXPECT_TRUE(normals.planes().empty());
  }
}

TEST(NormalConstraint, RightPerturbationAndSignInvariance) {
  const Vec n = Vec(1, 2, 3).normalized(), b = Vec(2, 1, 3).normalized();
  const Mat R = Eigen::AngleAxisd(.63, Vec(2, -1, 1).normalized()).toRotationMatrix();
  const Vec m = R * b;
  const Mat S = Mat::Identity() - m * m.transpose();
  const Vec residual = S * R * n;
  Mat J;
  constexpr double step = 1e-6;
  for (int i = 0; i < 3; ++i) {
    const Eigen::AngleAxisd delta(step, Vec::Unit(i));
    J.col(i) = S * R * (delta * n - delta.inverse() * n) / (2. * step);
  }
  for (double a : {-1., 1.})
    for (double c : {-1., 1.}) {
      Mat info = Mat::Identity();
      Vec rhs = Vec::Ones();
      const ScanPlane scan{Vec::Zero(), a * n, 25.};
      ASSERT_TRUE(addNormalConstraint(scan, c * b, .1, info, rhs));
      EXPECT_TRUE(info.isApprox(Mat::Identity() + 2.5 * J.transpose() * J, 1e-8));
      EXPECT_TRUE(rhs.isApprox(Vec::Ones() - 2.5 * J.transpose() * residual, 1e-8));
    }
}

TEST(NormalConstraint, NullAxisAndRejection) {
  const ScanPlane scan{Vec::Zero(), Vec::UnitZ(), 10.};
  Mat info = Mat::Zero();
  Vec rhs = Vec::Zero();
  ASSERT_TRUE(addNormalConstraint(scan, -Vec::UnitZ(), .1, info, rhs));
  EXPECT_TRUE(info.isApprox(Mat::Identity() - Vec::UnitZ() * Vec::UnitZ().transpose()));
  EXPECT_TRUE(rhs.isZero());
  ASSERT_TRUE(addNormalConstraint(scan, Vec(std::sqrt(.51), 0, .7), .1, info, rhs));
  const Mat before = info;
  const Vec prior = rhs;
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(addNormalConstraint(scan, Vec(std::sqrt(1. - .699 * .699), 0, .699), .1, info, rhs));
  EXPECT_FALSE(addNormalConstraint(scan, Vec(0, 0, 2), .1, info, rhs));
  EXPECT_FALSE(addNormalConstraint(scan, Vec(nan, 0, 1), .1, info, rhs));
  EXPECT_FALSE(addNormalConstraint({Vec::Zero(), Vec(0, 0, 2), 1.}, Vec::UnitZ(), .1, info, rhs));
  EXPECT_FALSE(addNormalConstraint({Vec::Zero(), Vec::UnitZ(), nan}, Vec::UnitZ(), .1, info, rhs));
  for (double w : {0., -1., nan, std::numeric_limits<double>::infinity()})
    EXPECT_FALSE(addNormalConstraint(scan, Vec::UnitZ(), w, info, rhs));
  EXPECT_EQ(info, before);
  EXPECT_EQ(rhs, prior);
}
}  // namespace
