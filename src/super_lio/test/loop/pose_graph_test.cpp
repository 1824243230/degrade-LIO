#include "super_lio/loop/pose_graph.h"

#include <gtest/gtest.h>

#include <limits>
#include <stdexcept>

namespace super_loop {
namespace {

Pose pose(double x, double y = 0., double z = 0., double yaw = 0.) {
  Pose p = Pose::Identity();
  p.linear() = Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  p.translation() = Eigen::Vector3d(x, y, z);
  return p;
}

TEST(PoseGraph, OdometryChainPreservesArbitraryWorldFrame) {
  PoseGraph graph;
  EXPECT_TRUE(graph.estimate().empty());
  const Pose first = pose(3., -5., 1.5, .9);
  const Pose second = first * pose(2., 1., .1, -.2);
  const Pose third = second * pose(-.3, .4, 1., 1.6);
  for (const Pose& p : {first, second, third}) graph.append(p);
  const auto result = graph.estimate();
  ASSERT_EQ(result.size(), 3u);
  EXPECT_TRUE(result[0].isApprox(first, 1e-9));
  EXPECT_TRUE(result[1].isApprox(second, 1e-9));
  EXPECT_TRUE(result[2].isApprox(third, 1e-9));
}

TEST(PoseGraph, LoopUsesHistoryFromCurrentAndFutureStepsUseRawOdometry) {
  PoseGraph graph({.2, .3, 3.});
  const Pose first = pose(4., -3., 1., .8);
  const Pose relative = pose(1., -.3, .2, 1.6);
  const Pose raw = first * relative * pose(.2, -.1, .1, .05);
  const Pose step = pose(.5, .1, 0., .2);
  graph.append(first);
  graph.append(raw);
  graph.closeLoop(0, 1, relative, Matrix6::Identity() * 1e4);
  graph.append(raw * step);
  const auto result = graph.estimate();
  ASSERT_EQ(result.size(), 3u);
  EXPECT_TRUE(result[0].isApprox(first, 1e-6));
  EXPECT_TRUE((result[0].inverse() * result[1]).isApprox(relative, .001));
  EXPECT_TRUE((result[1].inverse() * result[2]).isApprox(step, 1e-6));
}

TEST(PoseGraph, DelayedClosureRedistributesDriftAndMovesDescendants) {
  PoseGraph graph({.002, .25, 3.});
  for (int i = 0; i < 5; ++i) graph.append(pose(4. + i));
  // The closure concerns nodes 1 and 3. Node 4 was added while matching ran.
  graph.closeLoop(1, 3, pose(1.), Matrix6::Identity() * 400.);
  const auto result = graph.estimate();
  ASSERT_EQ(result.size(), 5u);
  // Two odometry steps predict 2 m, the loop measures 1 m with sigma 0.05.
  const double span = 1. + .05 * .05 / (2. * .25 * .25 + .05 * .05);
  EXPECT_NEAR(result[1].translation().x(), 5., 1e-6);
  EXPECT_NEAR(result[2].translation().x(), 5. + .5 * span, 1e-6);
  EXPECT_NEAR(result[3].translation().x(), 5. + span, 1e-6);
  EXPECT_NEAR(result[4].translation().x(), 6. + span, 1e-6);
}

TEST(PoseGraph, ObliqueInformationPreservesCrossTerms) {
  PoseGraph graph({.001, 1., 3.});
  graph.append(pose(0.));
  graph.append(pose(1.));
  Matrix6 omega = Matrix6::Identity();
  omega.block<2, 2>(3, 3) << 2., 1., 1., 2.;
  graph.closeLoop(0, 1, pose(0.), omega);
  // With unit translation covariance, solve (I + omega_xy) p = [1, 0].
  const auto result = graph.estimate();
  EXPECT_NEAR(result[1].translation().x(), .375, 1e-5);
  EXPECT_NEAR(result[1].translation().y(), -.125, 1e-5);
}

TEST(PoseGraph, HuberLimitsLargeWhitenedResidual) {
  PoseGraph graph({.002, .01, 2.});
  graph.append(pose(0.));
  graph.append(pose(1.));
  graph.closeLoop(0, 1, pose(6.), Matrix6::Identity() * 100.);
  // With the block norm above the Huber threshold, the offset is
  // huber * sigma_odom^2 / sigma_loop = .002 instead of the L2 offset .0495.
  const auto result = graph.estimate();
  EXPECT_NEAR(result[1].translation().x(), 1.002, 1e-5);
}

TEST(PoseGraph, InvalidInputsDoNotInsertNodesOrCorruptGraph) {
  const double nan = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(PoseGraph({0., .1, 3.}), std::invalid_argument);
  EXPECT_THROW(PoseGraph({.1, nan, 3.}), std::invalid_argument);
  EXPECT_THROW(PoseGraph({.1, .1, -1.}), std::invalid_argument);
  PoseGraph graph;
  graph.append(pose(0.));
  Pose reflection = Pose::Identity();
  reflection(0, 0) = -1.;
  EXPECT_THROW(graph.append(reflection), std::invalid_argument);
  graph.append(pose(1.));
  Matrix6 bad = Matrix6::Identity();
  EXPECT_THROW(graph.closeLoop(1, 0, pose(-1.), bad), std::invalid_argument);
  EXPECT_THROW(graph.closeLoop(1, 1, pose(0.), bad), std::invalid_argument);
  EXPECT_THROW(graph.closeLoop(0, 2, pose(1.), bad), std::invalid_argument);
  EXPECT_THROW(graph.closeLoop(0, 1, pose(nan), bad), std::invalid_argument);
  bad(0, 1) = 2.;
  EXPECT_THROW(graph.closeLoop(0, 1, pose(1.), bad), std::invalid_argument);
  bad(1, 0) = 2.;
  EXPECT_THROW(graph.closeLoop(0, 1, pose(1.), bad), std::invalid_argument);
  bad(1, 0) = nan;
  EXPECT_THROW(graph.closeLoop(0, 1, pose(1.), bad), std::invalid_argument);
  const auto result = graph.estimate();
  ASSERT_EQ(result.size(), 2u);
  EXPECT_TRUE(result[1].isApprox(pose(1.), 1e-9));
}

}  // namespace
}  // namespace super_loop
