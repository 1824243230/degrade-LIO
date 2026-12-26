#include "super_lio/lio/static_imu_init.h"

#include <deque>
#include <gtest/gtest.h>
#include <limits>
#include <stdexcept>

namespace {

using Vec = Eigen::Vector3f;
using LI2Sup::StaticImuInit;

struct Sample {
  double secs;
  Vec acc{0.f, 0.f, 9.81f};
  Vec gyr{0.012f, -0.001f, 0.005f};
};
using Batch = std::deque<Sample>;

void check(bool condition, const char* message) {
  if (!condition) throw std::runtime_error(message);
}

Batch samples(int first, int count) {
  Batch batch;
  for (int i = first; i < first + count; ++i) {
    batch.push_back({1700000000. + i * 0.01});
  }
  return batch;
}

TEST(StaticImuInit, MotionRejection) {
  StaticImuInit init;
  init.configure(0.1, 0.05, 0.10, 9.81, 10);
  Vec gyro = Vec::Zero(), acc = Vec::Zero();
  auto moving = samples(0, 16);
  for (auto& sample : moving) sample.acc.z() += 2.f;
  check(!init.update(moving, gyro, acc), "constant excess acceleration accepted");
  moving = samples(16, 16);
  for (std::size_t i = 0; i < moving.size(); ++i) moving[i].acc.x() = i % 2 ? 0.4f : -0.4f;
  check(!init.update(moving, gyro, acc), "varying acceleration accepted");
  moving = samples(32, 16);
  moving.back().gyr = Vec(0.04f, 0.04f, 0.f);
  check(!init.update(moving, gyro, acc), "single gyro norm spike accepted");
  check(!init.update(samples(48, 8), gyro, acc), "motion left the window too early");
  check(gyro.isZero() && acc.isZero(), "rejection changed output");
  check(init.update(samples(56, 5), gyro, acc), "did not recover once motion aged out");
  check(gyro.isApprox(Sample{0}.gyr) && acc.isApprox(Sample{0}.acc), "wrong stationary mean");
}

TEST(StaticImuInit, WindowAndGravity) {
  StaticImuInit init;
  Vec gyro, acc;
  check(!init.update(Batch{}, gyro, acc), "empty input accepted");
  check(!init.update(samples(0, 85), gyro, acc), "short window accepted");
  check(init.update(samples(85, 16), gyro, acc), "full one-second window rejected");
  check(!init.update(samples(101, 5), gyro, acc), "accepted window reused");
  init.configure(1., 0.05, 0.10, 9.81, 3);
  const Vec tilted(0.f, 5.886f, 7.848f);
  Batch batch{{0., tilted}, {0., tilted}, {1., tilted}};
  check(!init.update(batch, gyro, acc), "duplicate counted towards minimum");
  init.reset();
  batch = {{1., tilted}, {1.5, tilted}, {2., tilted}};
  batch[1].gyr.x() += 0.003f;
  batch[1].acc.x() += 0.03f;
  batch[2].acc.x() -= 0.03f;
  check(init.update(batch, gyro, acc), "tilted stationary IMU rejected");
  check(gyro.isApprox(Vec(0.013f, -0.001f, 0.005f)), "bias mean incorrect");
  check((-9.81f * acc.normalized()).isApprox(-tilted), "gravity in IMU frame incorrect");
}

TEST(StaticImuInit, InvalidData) {
  StaticImuInit init;
  Vec gyro, acc;
  auto batch = samples(0, 101);
  batch.back().acc.z() = std::numeric_limits<float>::quiet_NaN();
  check(!init.update(batch, gyro, acc), "NaN acceleration accepted");
  check(!init.update(samples(101, 5), gyro, acc), "invalid IMU bridged");
  check(!init.update(samples(0, 80), gyro, acc), "clock reset bridged");
  check(!init.update(samples(300, 30), gyro, acc), "sampling gap bridged");
  check(init.update(samples(330, 72), gyro, acc), "fresh data rejected after gap");
  batch = samples(0, 101);
  for (auto& sample : batch) sample.acc = Vec::UnitZ();
  check(!init.update(batch, gyro, acc), "acceleration in g mistaken for SI units");
  init.configure(1., 0.01, 0.10, 9.81);
  check(!init.update(samples(0, 101), gyro, acc), "custom gyro limit ignored");
  try {
    init.configure(1., 0.05, std::numeric_limits<double>::infinity(), 9.81);
    check(false, "infinite threshold accepted");
  } catch (const std::invalid_argument&) {
  }
}

}  // namespace
