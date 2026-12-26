#include "super_lio/loop/backend.h"

#include <cstdio>
#include <filesystem>
#include <gtest/gtest.h>
#include <random>

namespace super_loop {
namespace {
Frame makeFrame(double t, double x) {
  Frame f{t, Pose::Identity(), {}};
  f.odom.translation().x() = x;
  // Repeatable asymmetric room. Two revisits must agree before adding a factor.
  std::mt19937 engine(73);
  std::uniform_real_distribution<float> coord(-2.f, 3.f);
  for (int i=0; i<1000; ++i) {
    float a = coord(engine), b = coord(engine);
    f.cloud.emplace_back(a, 2.f*b, -1.);
    f.cloud.emplace_back(-2., 2.f*a, b);
    f.cloud.emplace_back(b, 4.f, a);
    f.cloud.emplace_back(b, -3.f, a);
    f.cloud.emplace_back(2.f, b/2.f, a/3.f);
  }
  return f;
}

TEST(LoopBackend, NoLoopPreservesAllOdometryIncludingNonKeyframes) {
  Backend backend({});
  for (int i=0; i<16; ++i) backend.process(makeFrame(1. + i*.1, .12*i));
  backend.finish();
  EXPECT_EQ(backend.keyframes().size(), 2u);
  EXPECT_EQ(backend.loopCount(), 0u);
  EXPECT_EQ(backend.attempts().size(), 0u);
  const auto path = backend.trajectory();
  ASSERT_EQ(path.size(), 16u);
  for (std::size_t i=0; i<path.size(); ++i)
    EXPECT_NEAR(path[i].translation().x(), i*.12, 1.e-8);
  EXPECT_FALSE(backend.globalMap(.2).empty());
  EXPECT_THROW(backend.process(makeFrame(9., 2.)),std::logic_error);
}

TEST(LoopBackend, PreventsSelfConfirmationAndChecksRotation) {
  Options o;
  o.submap_half_width = 0;
  o.search_radius_m = .8;
  o.scan.exclude_seconds = 20.;
  o.graph.odom_translation_sigma = .15;
  Backend backend(o);
  backend.process(makeFrame(1., 0.));
  backend.process(makeFrame(2., 2.));
  backend.process(makeFrame(3., 5.));
  auto alias = makeFrame(30., .1);
  alias.odom.linear() = Eigen::AngleAxisd(3.14, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  backend.process(alias);
  ASSERT_EQ(backend.attempts().size(), 1u);
  EXPECT_EQ(backend.attempts().back().reason, "coarse_rotation");
  backend.process(makeFrame(31., .1));
  EXPECT_EQ(backend.loopCount(), 0u);
  EXPECT_EQ(backend.attempts().back().reason, "pending");
  backend.process(makeFrame(32., 2.1));
  backend.finish();
  ASSERT_EQ(backend.loopCount(), 1u);
  EXPECT_EQ(backend.attempts().back().reason, "accepted");
  EXPECT_LT(std::abs(backend.trajectory().back().translation().x() - 2.), .1);
  EXPECT_TRUE(backend.trajectory().back().isApprox(backend.optimized().back(), 1.e-6));
  EXPECT_EQ(backend.samples().back().odom.translation().x(), 2.1);
}

TEST(LoopBackend, InvalidInputAndTruncatedFrames) {
  Options opts;
  opts.confirmation_frames = 2;
  EXPECT_THROW(Backend{opts},std::invalid_argument);
  Backend backend({});
  auto frame = makeFrame(1., 0.);
  backend.process(frame);
  EXPECT_THROW(backend.process(frame), std::invalid_argument);
  frame.stamp = 2.;
  frame.odom.linear()(2,2) = -1.;
  EXPECT_THROW(backend.process(frame), std::invalid_argument);
  EXPECT_EQ(backend.keyframes().size(), 1u);
  std::stringstream input("bad");
  EXPECT_THROW(readFrame(input, frame), std::runtime_error);
}

TEST(LoopBackend, ExportRefusesExistingDirectory) {
  Backend backend({});
  backend.process(makeFrame(1., 0.));
  backend.finish();
  EXPECT_THROW(backend.save(std::filesystem::temp_directory_path().string()), std::runtime_error);
}
}  // namespace
}  // namespace super_loop
