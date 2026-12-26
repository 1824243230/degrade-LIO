#include "super_lio/loop/registration.h"

#include <cmath>
#include <limits>
#include <random>
#include <Eigen/Cholesky>
#include <gtest/gtest.h>

namespace super_loop {
namespace {

Cloud room() {
  std::mt19937 rng(42);
  std::uniform_real_distribution<float> unit(0.f, 1.f);
  Cloud cloud;
  for (int i = 0; i < 1500; ++i) {
    const float x = 9.f * unit(rng) - 3.f, y = 7.f * unit(rng) - 2.f;
    const float z = 4.f * unit(rng) - 1.f;
    cloud.emplace_back(x, y, -1.02f);
    cloud.emplace_back(x, 4.9f, z);
    cloud.emplace_back(5.95f, y, z);
    cloud.emplace_back(.4f + unit(rng), 3.f * unit(rng), .86f);
    cloud.emplace_back(-2.85f, y, z);
    cloud.emplace_back(x / 2.f, -2.03f, z);
  }
  return cloud;
}

TEST(LoopRegistration, KISSAndGICPReturnTargetFromSource) {
  const auto target = room();
  Pose truth = Pose::Identity();
  truth.translation() = Eigen::Vector3d(1.4, -.7, .35);
  truth.linear() = Eigen::AngleAxisd(.52, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  Cloud source;
  for (const auto& point : target)
    source.push_back((truth.inverse() * point.cast<double>()).cast<float>());
  const auto result = registerLoop(target, source, {});
  ASSERT_TRUE(result.accepted) << result.reason << " inliers " << result.coarse_inliers;
  EXPECT_NEAR((result.target_from_source.translation() - truth.translation()).norm(), 0., .04);
  EXPECT_NEAR(Eigen::AngleAxisd(result.target_from_source.linear().transpose() * truth.linear()).angle(), 0., .02);
  EXPECT_GT(result.overlap, .95);
  EXPECT_LT(result.rmse, .1);
  EXPECT_EQ(result.information.llt().info(), Eigen::Success);
}

TEST(LoopRegistration, FiltersInvalidCloudsAndThresholds) {
  const auto points = room();
  auto invalid = points;
  invalid[2].x() = std::numeric_limits<float>::quiet_NaN();
  EXPECT_FALSE(registerLoop(points, {}, {}).accepted);
  EXPECT_FALSE(registerLoop(points, invalid, {}).accepted);
  RegistrationOptions o;
  o.min_overlap = 1.1;
  EXPECT_FALSE(validRegistrationOptions(o));
  EXPECT_FALSE(registerLoop(points, points, o).accepted);
}

TEST(LoopRegistration, RejectsCorrespondencesCoveringOnlyOneCloud) {
  const auto source = room();
  auto target = source;
  for (const auto& point : source)
    target.emplace_back(15.f + point.x(), 2.f * point.y(), 2.f * point.z());
  // All source points have a neighbour, but most target points have none.
  RegistrationOptions options;
  options.min_overlap = .85;
  const auto result = registerLoop(target, source, options);
  EXPECT_FALSE(result.accepted);
  EXPECT_EQ(result.reason, "gicp_overlap");
  EXPECT_GT(result.inliers, 100);
  EXPECT_LT(result.overlap, options.min_overlap);
}

TEST(LoopRegistration, WeakAxisGetsLessInformationAndSampleCountDoesNotChangeIt) {
  RegistrationOptions o;
  Matrix6 h = Matrix6::Identity();
  h.topLeftCorner<3,3>() *= 16.;
  // Only translation along the diagonal of the XY plane is weak.
  const Eigen::Vector3d axis = Eigen::Vector3d(1., 1., 0.).normalized();
  h.bottomRightCorner<3,3>() -= .999 * axis * axis.transpose();
  Matrix6 info, scaled, fixed;
  ASSERT_EQ(registrationInformation(h, o, info), 1);
  EXPECT_EQ(registrationInformation(1000. * h, o, scaled), 1);
  EXPECT_TRUE(scaled.isApprox(info, 1e-8));
  EXPECT_EQ(info.llt().info(), Eigen::Success);
  EXPECT_TRUE(info.isApprox(info.transpose()));
  o.adaptive = false;
  EXPECT_EQ(registrationInformation(h, o, fixed), 1);
  const auto gain = [&](const Matrix6& m) {
    return axis.dot(m.bottomRightCorner<3,3>() * axis) / fixed(3,3);
  };
  // Spectrum ratio 0.001 at threshold 0.01 gives exactly 1% information.
  EXPECT_NEAR(gain(info), .01, 1.e-10);
  EXPECT_DOUBLE_EQ(info(5,5), fixed(5,5));
  o.adaptive = true;
  o.weak_ratio = .035;
  ASSERT_EQ(registrationInformation(h, o, info), 1);
  EXPECT_NEAR(gain(info), std::pow(.001/.035, 2), 1.e-10);
}

TEST(LoopRegistration, RejectsInvalidHessian) {
  Matrix6 info;
  EXPECT_EQ(registrationInformation(Matrix6::Zero(), {}, info), -1);
  EXPECT_EQ(registrationInformation(-Matrix6::Identity(), {}, info), -1);
  EXPECT_EQ(registrationInformation(Matrix6::Constant(std::numeric_limits<double>::quiet_NaN()), {}, info), -1);
}

}  // namespace
}  // namespace super_loop
