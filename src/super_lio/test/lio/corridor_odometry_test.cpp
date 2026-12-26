#include "super_lio/lio/corridor_odometry.h"
#include <gtest/gtest.h>
#include <limits>
#include <stdexcept>

using namespace BASIC;
using namespace LI2Sup;

namespace {
void check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

std::deque<IMUData> samples(int frame, float rate) {
  std::deque<IMUData> readings;
  for (int i = 1; i <= 20; ++i)
    readings.push_back({(frame * 20 + i) * .005, V3(0, 0, 9.81f), V3(0, 0, rate)});
  return readings;
}

void trajectory(float measured, float drift) {
  CorridorOdometry correction;
  NavState output;
  const float bias = .0005f;
  correction.initialize(V3(0, 0, bias), 9.81, 1., 11.);
  for (int i = 0; i < 60; ++i) {
    const auto batch = samples(i, measured + bias);
    const M3 r = Eigen::AngleAxisf((measured + drift) * i * .1f, V3::UnitZ()).toRotationMatrix();
    SysState state(batch.back().secs, SO3(r), V3(.1f * i, 0, 0), V3::UnitX());
    if (i == 5) {
      auto gap = batch;
      gap.erase(gap.begin(), gap.begin() + 5);
      const double previous = output.timestamp;
      check(!correction.update(state, gap, output) && output.timestamp == previous, "IMU gap");
    }
    check(correction.update(state, batch, output), "continuous scan");
    const auto& transform = correction.worldFromLocal();
    check((transform * state.p).isApprox(output.p, 1.e-5f) &&
          (transform.R_ * state.R.R_).isApprox(output.R.R_, 1.e-5f) &&
          (transform.R_ * state.v).isApprox(output.v, 1.e-5f), "inconsistent frame transform");
    check(!correction.update(state, batch, output), "duplicate scan accepted");
  }
  // A real turn is retained. For a spurious turn only the one-second lag remains.
  const float expected = measured * 5.9f + drift * .95f;
  check(std::abs(output.R.yaw() - expected) < .001f, "heading integration or bias");
}

TEST(CorridorOdometry, RealTurn) { trajectory(.15f, 0.f); }
TEST(CorridorOdometry, SpuriousTurn) { trajectory(0.f, .05f); }
TEST(CorridorOdometry, Straight) { trajectory(0.f, 0.f); }

TEST(CorridorOdometry, FirstGapUsesLastActualImuAndAllowsRetry) {
  CorridorOdometry correction;
  correction.initialize(V3::Zero(), 9.81, 1., 11., .03);
  NavState out;
  auto initial = samples(0, 0.f);
  initial.pop_back();  // Last real IMU at 95 ms, scan ends at 100 ms.
  ASSERT_TRUE(correction.update(SysState(.1, SO3(), V3::Zero()), initial, out));
  const SysState next(.2, SO3(), V3::UnitX());
  auto gap = samples(1, 0.f);
  gap.erase(gap.begin(), gap.begin() + 2);
  gap.front().secs = .116;  // 21 ms gap, but only 16 ms after scan end.
  EXPECT_FALSE(correction.update(next, gap, out));
  EXPECT_DOUBLE_EQ(out.timestamp, .1);
  ASSERT_TRUE(correction.update(next, samples(1, 0.f), out));
  EXPECT_DOUBLE_EQ(out.timestamp, .2);
}

TEST(CorridorOdometry, RejectsGapAcrossTimeZeroWithoutChangingHeading) {
  CorridorOdometry correction;
  correction.initialize(V3::Zero(), 9.81, 1., 11., .03);
  NavState out;
  const std::deque<IMUData> initial{{-.004, V3(0, 0, 9.81f), V3::Zero()}};
  ASSERT_TRUE(correction.update(SysState(0.), initial, out));
  const SysState next(.1, SO3(), V3::UnitX());
  auto gap = samples(0, .5f);
  gap.erase(gap.begin(), gap.begin() + 3);  // 24 ms from the last real reading.
  EXPECT_FALSE(correction.update(next, gap, out));
  EXPECT_DOUBLE_EQ(out.timestamp, 0.);
  ASSERT_TRUE(correction.update(next, samples(0, 0.f), out));
  EXPECT_EQ(out.p, V3::UnitX());
  EXPECT_EQ(out.R.R_, M3::Identity());
}

TEST(CorridorOdometry, RelativeTimesBeforeZeroKeepThePreviousHeading) {
  CorridorOdometry correction;
  correction.initialize(V3::Zero(), 9.81, 1., 11.);
  NavState out;
  for (int i = 0; i < 2; ++i) {
    auto imu = samples(i, .5f);
    for (auto& sample : imu) sample.secs -= .3;
    ASSERT_TRUE(correction.update(SysState(imu.back().secs), imu, out));
  }
  EXPECT_NEAR(out.R.yaw(), .05 * (1. - std::exp(-.1)), 1.e-8);
}

TEST(CorridorOdometry, FailedDisplacementEstimateCanBeRetried) {
  CorridorOdometry correction;
  correction.initialize(V3::Zero(), 9.81, 1., 11., .03);
  NavState out;
  ASSERT_TRUE(correction.update(SysState(0.), {{0., V3(0, 0, 9.81f), V3::Zero()}}, out));
  // The stamps are ordered but the implied speed squared overflows.
  constexpr double short_dt = 1.e-200;
  ASSERT_FALSE(correction.update(SysState(short_dt, SO3(), V3::UnitX()),
                                 {{short_dt, V3(0, 0, 9.81f), V3::Zero()}}, out));
  EXPECT_DOUBLE_EQ(out.timestamp, 0.);
  EXPECT_EQ(out.p, V3::Zero());
  EXPECT_EQ(correction.worldFromLocal().t_, V3::Zero());
  ASSERT_TRUE(correction.update(SysState(.1, SO3(), V3::UnitX()), samples(0, 0.f), out));
  EXPECT_EQ(out.p, V3::UnitX());
}

TEST(CorridorOdometry, InclusiveScanGapAtEpochTime) {
  CorridorOdometry correction;
  correction.initialize(V3::Zero(), 9.81, 1., 11.);
  constexpr double epoch = 1700000000.;
  NavState out;
  ASSERT_TRUE(correction.update(SysState(epoch), {{epoch, V3(0, 0, 9.81f), V3::Zero()}}, out));
  auto batch = samples(0, 0.f);
  for (const auto& sample : samples(1, 0.f)) batch.push_back(sample);
  for (auto& sample : batch) sample.secs += epoch;
  EXPECT_FALSE(correction.update(SysState(epoch + .20001), batch, out));
  EXPECT_DOUBLE_EQ(out.timestamp, epoch);
  ASSERT_TRUE(correction.update(SysState(epoch + .2), batch, out));
  EXPECT_DOUBLE_EQ(out.timestamp, epoch + .2);
}

TEST(CorridorOdometry, BoundsRevisitsAndStopsWithoutScalingLocalMotion) {
  CorridorOdometry correction;
  constexpr double ratio = .03;
  correction.initialize(V3::Zero(), 9.81, 1., 11., ratio);
  NavState out;
  V3 last_offset = V3::Zero(), position = V3::Zero();
  const V3 direction = V3(3, -4, 0).normalized();
  float peak = 0.f;
  // Force an inertial mismatch, stop, then retrace the same positions.
  for (int i = 0; i <= 320; ++i) {
    const auto imu = samples(i, 0.f);
    const float step = i == 0 ? 0.f : i < 20 ? .05f : i < 150 ? .35f : i < 170 ? 0.f : -.35f;
    position += step * direction;
    const SysState local(imu.back().secs, SO3(), position);
    ASSERT_TRUE(correction.update(local, imu, out));
    const V3 offset = out.p - position;
    EXPECT_LE((offset - last_offset).norm(), ratio * std::abs(step) + 1e-5);
    EXPECT_TRUE((correction.worldFromLocal() * position).isApprox(out.p, 1e-5f));
    if (i >= 150 && i < 170) EXPECT_EQ(last_offset, offset);
    peak = std::max(peak, offset.norm());
    last_offset = offset;
  }
  EXPECT_GT(peak, .1f);
  correction.initialize(V3::Zero(), 9.81, 1., 11., ratio);
  const auto imu = samples(0, 0.f);
  ASSERT_TRUE(correction.update(SysState(imu.back().secs, SO3(), position), imu, out));
  EXPECT_EQ(position, out.p);
}

TEST(CorridorOdometry, RejectsInvalidCorrectionRatio) {
  CorridorOdometry correction;
  for (double ratio : {-1., 1., std::numeric_limits<double>::quiet_NaN(),
                       std::numeric_limits<double>::infinity()})
    EXPECT_THROW(correction.initialize(V3::Zero(), 9.81, 1., 11., ratio), std::invalid_argument);
}

}  // namespace
