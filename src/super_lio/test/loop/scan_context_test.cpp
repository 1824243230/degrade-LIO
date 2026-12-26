#include "super_lio/loop/scan_context.h"

#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <stdexcept>

namespace super_loop {
namespace {
constexpr double kPi = 3.14159265358979323846;
// Asymmetric radial structure with two heights per occupied sector.
Cloud scene(int offset = 0) {
  Cloud points;
  for (int i = 0; i < 60; ++i) {
    const double angle = i * kPi / 30.;
    for (int ring : {i * i % 7, 7 + i % 3}) {
      const double radius = 1.5 * (offset + ring + .5);
      points.emplace_back(radius * std::cos(angle), radius * std::sin(angle),
                          -.7 + .02 * i + .1 * ring);
    }
  }
  return points;
}

TEST(ScanContext, ReturnsHistoricalFromCurrentYawIncludingReverse) {
  for (double yaw : {0., kPi / 3., -kPi / 2., kPi}) {
    ScanContext index;
    const Cloud history = scene();
    EXPECT_TRUE(index.queryAndAdd(history, 1.).empty());
    Cloud query;
    const Eigen::AngleAxisf inverse_yaw(-yaw, Eigen::Vector3f::UnitZ());
    for (const auto& point : history) query.emplace_back(inverse_yaw * point);
    const auto matches = index.queryAndAdd(query, 31.);
    ASSERT_EQ(matches.size(), 1u);
    EXPECT_EQ(matches[0].index, 0u);
    EXPECT_NEAR(matches[0].distance, 0., 1.e-5);
    EXPECT_NEAR(std::remainder(matches[0].yaw - yaw, 2. * kPi), 0., 1.e-6);
  }
}

TEST(ScanContext, FiltersBeforeShortlistingAndDoesNotSkipIndexNumbers) {
  ScanOptions opt;
  opt.top_k = 2;
  ScanContext index(opt);
  const Cloud cloud = scene();
  for (int i = 0; i < 50; ++i) index.queryAndAdd(cloud, .1 * i);
  index.queryAndAdd({}, 5.);
  index.queryAndAdd(cloud, 6.);
  index.queryAndAdd(cloud, 7.);
  index.queryAndAdd(cloud, 8.);
  index.queryAndAdd(cloud, 9.);
  // Skip over more identical keys than the shortlist holds. Only the
  // first three subsequent valid keyframes are old enough.
  const auto matches = index.queryAndAdd(cloud, 38., [](std::size_t i) { return i >= 50; });
  ASSERT_EQ(matches.size(), 2u);
  EXPECT_EQ(matches[0].index, 51u);
  EXPECT_EQ(matches[1].index, 52u);
}

TEST(ScanContext, RejectsDifferentRingsAndInsufficientAngularSupport) {
  ScanContext index;
  const auto reference = scene();
  index.queryAndAdd(reference, 0.);
  EXPECT_TRUE(index.queryAndAdd(scene(10), 30.).empty());
  const Cloud sparse(reference.begin(), reference.begin() + 12);
  EXPECT_TRUE(index.queryAndAdd(sparse, 31.).empty());
  const Cloud invalid{{NAN, 0, 0}, {0, 1, INFINITY}, {0, 0, 0}, {43, 0, 0}, {0, 90, 1}};
  EXPECT_TRUE(index.queryAndAdd(invalid, 32.).empty());
  Cloud query = reference;
  query.insert(query.end(), invalid.begin(), invalid.end());
  const auto matches = index.queryAndAdd(query, 33.);
  ASSERT_EQ(matches.size(), 1u);
  EXPECT_EQ(matches.front().index, 0u);
  EXPECT_NEAR(matches.front().distance, 0., 1.e-5);
}

TEST(ScanContext, PrefersMoreAngularOverlapAndKeepsMaximumHeightPerBin) {
  ScanContext index;
  const Cloud reference = scene();
  const Cloud partial(reference.begin(), reference.end() - 24);
  index.queryAndAdd(partial, 0.);
  index.queryAndAdd(reference, 1.);
  Cloud query = reference;
  for (auto point : reference) {
    point.z() -= .5f;
    query.push_back(point);
  }
  const auto matches = index.queryAndAdd(query, 31.);
  ASSERT_EQ(matches.size(), 2u);
  EXPECT_EQ(matches[0].index, 1u);
  EXPECT_EQ(matches[1].index, 0u);
  EXPECT_NEAR(matches[0].distance, 0., 1.e-5);
  EXPECT_NEAR(matches[1].distance, .2, 1.e-5);
}

TEST(ScanContext, ValidatesConfigurationAndTimestampsBeforeMutatingHistory) {
  ScanOptions opts;
  opts.top_k = 0;
  EXPECT_THROW(ScanContext{opts}, std::invalid_argument);
  opts = {};
  opts.max_radius = std::numeric_limits<double>::quiet_NaN();
  EXPECT_THROW(ScanContext{opts}, std::invalid_argument);
  opts = {};
  opts.max_distance = 1.2;
  EXPECT_THROW(ScanContext{opts}, std::invalid_argument);
  opts = {};
  opts.exclude_seconds = 0.;
  ScanContext index(opts);
  const auto points = scene();
  EXPECT_TRUE(index.queryAndAdd(points, 1.).empty());
  EXPECT_THROW(index.queryAndAdd(points, .1), std::invalid_argument);
  EXPECT_THROW(index.queryAndAdd(points, NAN), std::invalid_argument);
  EXPECT_EQ(index.queryAndAdd(points, 2.).size(), 1u);
}

}  // namespace
}  // namespace super_loop
