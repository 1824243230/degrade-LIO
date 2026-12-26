#include "super_lio/lio/super_lio.h"
#include <gtest/gtest.h>
#include <filesystem>
#include <limits>

namespace {
using namespace BASIC;
using namespace LI2Sup;

IMUData reading(double t, float rate = 0.f) {
  return {t, V3(0, 0, g_gravity_norm), V3(0, 0, rate)};
}

void initialize(ESKF& filter) {
  filter.SetInitialConditions({}, V3::Zero(), V3::Zero(), 1., V3(0, 0, -g_gravity_norm));
  filter.SetX(SysState(1., SO3(), V3::Zero(), V3::UnitX()));
  filter.SetImuAnchor(reading(1.));
  filter.init_ = true;
}

void noObservation(const ESKF::KFState&, M6& info, V6& rhs) {
  info.setZero();
  rhs.setZero();
}

TEST(Propagation, DoesNotLoseTimeBetweenRealSamplesAtScanBoundary) {
  ESKF filter;
  initialize(filter);
  filter.SetObsTime(1.103);
  ASSERT_TRUE(filter.Predict(reading(1.100)));
  ASSERT_TRUE(filter.UpdateObserve(noObservation));
  filter.SetObsTime(1.205);
  ASSERT_TRUE(filter.Predict(reading(1.105)));
  EXPECT_NEAR(filter.GetNavState().p.x(), .105, 1.e-6);
}

TEST(Propagation, RejectsInvalidSamplesWithoutChangingHistory) {
  ESKF filter;
  initialize(filter);
  filter.SetObsTime(1.1);
  EXPECT_FALSE(filter.Predict(reading(.99, 1.f)));
  EXPECT_FALSE(filter.Predict(reading(1., 1.f)));
  EXPECT_FALSE(filter.Predict(reading(1.02, std::numeric_limits<float>::quiet_NaN())));
  ASSERT_TRUE(filter.Predict(reading(1.05)));
  EXPECT_TRUE(filter.GetNavState().R.R_.isIdentity(1.e-6));
  EXPECT_NEAR(filter.GetNavState().p.x(), .05, 1.e-6);
}

TEST(Propagation, HighRateUsesCorrectedBoundaryReading) {
  ESKF filter;
  initialize(filter);
  DynamicState imu, robot;
  filter.Predict(reading(1.01), imu, robot);
  ASSERT_TRUE(filter.Predict(reading(1.06, 2.f), imu, robot));
  filter.SetObsTime(1.05);
  ASSERT_TRUE(filter.Predict(reading(1.05)));
  ASSERT_TRUE(filter.UpdateObserve(noObservation));
  // Replay the pending sample following the scan correction.
  ASSERT_TRUE(filter.Predict(reading(1.06, 2.f), imu, robot));
  EXPECT_NEAR(SO3(imu.R).yaw(), .01, 1.e-6);
  EXPECT_FALSE(filter.Predict(reading(1.06), imu, robot));
  ASSERT_TRUE(filter.Predict(reading(1.07, 2.f), imu, robot));
  EXPECT_NEAR(SO3(imu.R).yaw(), .03, 1.e-6);
}

TEST(Propagation, DetectsOutagesBeforeIntegrationAndResumesFromFreshAnchor) {
  MeasureGroup group;
  const double t = 1700000000.;
  group.imu = {reading(t + .2), reading(t + .4)};
  EXPECT_FALSE(group.hasImuGap(t));
  group.imu.push_back(reading(t + .71));
  EXPECT_TRUE(group.hasImuGap(t));
  EXPECT_TRUE(group.hasImuGap(t - .1));
  ESKF filter;
  initialize(filter);
  filter.SetObsTime(1.02);
  EXPECT_FALSE(filter.Predict(reading(1.31, 2.f)));
  EXPECT_DOUBLE_EQ(1., filter.GetTime());
  filter.SetImuAnchor(reading(1.31));
  filter.SetObsTime(1.41);
  ASSERT_TRUE(filter.Predict(reading(1.32)));
  EXPECT_NEAR(.01, filter.GetNavState().p.x(), 1.e-6);
}

TEST(Propagation, RepeatedCorrectionsKeepRotationsOrthonormal) {
  ESKF filter;
  initialize(filter);
  for (int scan = 0; scan < 100; ++scan) {
    filter.SetObsTime(1. + (scan + 1) * .1);
    for (int i = 1; i <= 20; ++i)
      ASSERT_TRUE(filter.Predict(reading(1. + (scan * 20 + i) * .005, .03f)));
    ASSERT_TRUE(filter.UpdateObserve(noObservation));
  }
  const M3 rotation = filter.GetNavState().R.R_;
  EXPECT_TRUE((rotation.transpose() * rotation).isIdentity(1.e-6));
}

TEST(Propagation, RobotTwistIncludesImuLeverArm) {
  ESKF filter;
  initialize(filter);
  const SE3 saved = g_odom_robo;
  const M3 rotation = Eigen::AngleAxis<scalar>(M_PI / 2, V3::UnitX()).toRotationMatrix();
  g_odom_robo = SE3(rotation, V3::UnitX());
  DynamicState imu, robot;
  const bool ok = filter.Predict(reading(1.01, 2.f), imu, robot);
  g_odom_robo = saved;
  ASSERT_TRUE(ok);
  EXPECT_TRUE(robot.v.isApprox(imu.v - imu.R.col(1), 1.e-6));
  EXPECT_TRUE(robot.w.isApprox(V3::UnitY(), 1.e-6));
}

TEST(Observation, RestoresPredictionIfLaterIterationFails) {
  ESKF filter;
  initialize(filter);
  const auto prior = filter.GetCov();
  int iter = 0;
  EXPECT_FALSE(filter.UpdateObserve([&](const ESKF::KFState&, M6& info, V6& rhs) {
    info.setIdentity();
    rhs.setOnes();
    if (++iter == 2) rhs[3] = std::numeric_limits<scalar>::quiet_NaN();
  }));
  EXPECT_EQ(iter, 2);
  EXPECT_TRUE(filter.GetCov() == prior);
  EXPECT_TRUE(filter.GetNavState().p.isZero());
  EXPECT_TRUE(filter.GetNavState().R.R_.isIdentity());
  EXPECT_TRUE(filter.UpdateObserve(noObservation));
  DynamicState imu, robot;
  ASSERT_TRUE(filter.Predict(reading(1.01), imu, robot));
  EXPECT_NEAR(imu.p.x(), .01, 1.e-6);
}

TEST(Observation, PreservesPoseVelocityCrossCovarianceWithRankOneLidar) {
  ESKF filter;
  ESKF::Options opts;
  opts.num_iterations_ = 1;
  filter.SetInitialConditions(opts, V3::Zero(), V3::Zero(), 1., V3(0, 0, -9.72));
  M18 prior = M18::Identity();
  prior(3,6) = prior(6,3) = .5;
  filter.SetCov(prior);
  ASSERT_TRUE(filter.UpdateObserve([](const ESKF::KFState&, M6& info, V6& rhs) {
    info.setZero();
    info(3,3) = 3;
    rhs.setZero();
    rhs[3] = 2;
  }));
  EXPECT_NEAR(filter.GetNavState().p.x(), .5, 1.e-6);
  EXPECT_NEAR(filter.GetNavState().v.x(), .25, 1.e-6);
  const auto cov = filter.GetCov();
  EXPECT_NEAR(cov(3,3), .25, 1.e-6);
  EXPECT_NEAR(cov(6,6), .8125, 1.e-6);
  EXPECT_NEAR(cov(3,6), .125, 1.e-6);
  EXPECT_TRUE(cov == cov.transpose());
  EXPECT_NEAR(filter.GetGravity().norm(), 9.72, 1.e-6);
}

TEST(Observation, ReducedSolveSatisfiesFullInformationEquation) {
  ESKF filter;
  initialize(filter);
  M18 prior = M18::Identity();
  for (int i = 0; i < 17; ++i)
    prior(i, i + 1) = prior(i + 1, i) = .24f;
  filter.SetCov(prior);
  M6 info = M6::Identity();
  info.diagonal() << .2f, 1.f, 10.f, 100.f, 1000.f, 0.f;
  info(0, 4) = info(4, 0) = 3.f;
  ASSERT_TRUE(filter.UpdateObserve([&](const ESKF::KFState&, M6& h, V6& rhs) {
    h = info;
    rhs.setZero();
  }));
  // (I + P H) posterior = P, with zero residual and no rotation reset.
  M18 lhs = M18::Identity();
  lhs.leftCols<6>() += prior.leftCols<6>() * info;
  EXPECT_TRUE((lhs * filter.GetCov()).isApprox(prior, 1.e-5));
  EXPECT_TRUE(filter.GetCov() == filter.GetCov().transpose());
}

TEST(Transforms, ExpressionConstructionAndLeftIncrement) {
  V6 xi;
  xi << .1f, -.2f, .3f, 1.f, 2.f, 3.f;
  const SE3 step(xi);
  EXPECT_TRUE(SE3(V6::Zero()).matrix().isIdentity());
  EXPECT_TRUE(SO3(step.R_).adjoint().isApprox(step.R_));
  const M4 matrix = step.matrix();
  const SE3 expr(matrix.block<4,4>(0,0));
  const V3 point(3, -4, 2);
  EXPECT_TRUE((expr * point).isApprox(step * point));
  SE3 updated;
  updated.update(xi);
  EXPECT_TRUE((updated * point).isApprox(step * point));
  EXPECT_TRUE((updated.inverse() * updated).matrix().isIdentity(1.e-5));
  xi.head<3>() = V3(1.e-9f, 0, 0);
  const SE3 small(xi);
  EXPECT_TRUE(small.log_vee().isApprox(xi, 1.e-6));
}

class Pipeline : public SuperLIO {
 public:
  Pipeline() {
    kf_ = std::make_shared<ESKF>();
    initialize(*kf_);
    scan_undistort_full_.reset(new PointCloudType);
    ds_undistort_.reset(new PointCloudType);
    point_map_.reset(new PointCloudType);
    for (float x : {.01f, .02f}) {
      PointType p;
      p.x = x;
      p.y = p.z = p.intensity = 0.f;
      scan_undistort_full_->push_back(p);
    }
  }
  bool map_init() override { return true; }
  bool checkGravity(bool align) {
    g_kf_align_gravity = align;
    g_lidar_robo_yaw.setIdentity();
    const V3 acceleration(0, .6f * g_gravity_norm, .8f * g_gravity_norm);
    for (int i = 0; i < 50; ++i)
      measures_.imu.push_back({.01 * i, acceleration, V3::Zero()});
    if (!kf_init()) return false;
    const auto rotation = kf_->GetNavState().R.R_;
    return rotation.isIdentity(1.e-6) != align &&
           (rotation * acceleration + kf_->GetGravity()).norm() < 1.e-5;
  }
  void start() {
    measures_.imu = {reading(1.5)};
    stateWaitMapInit();
    EXPECT_DOUBLE_EQ(kf_->GetTime(), 1.5);
  }
  std::size_t downsample() {
    DownSample();
    return ds_undistort_->size();
  }
  void save() {
    output_map_name_ = g_map_name;
    *point_map_ = *scan_undistort_full_;
    pending_scans_ = 1;
    saveMap();
  }
};

TEST(Pipeline, GravityCompensatesTiltWithAndWithoutAlignment) {
  g_frontend = {};
  EXPECT_TRUE(Pipeline().checkGravity(false));
  EXPECT_TRUE(Pipeline().checkGravity(true));
}

TEST(Pipeline, MapEndAndDownsamplingSwitch) {
  Pipeline p;
  g_frontend = {};
  p.start();
  g_enable_downsample = false;
  EXPECT_EQ(p.downsample(), 2u);
  g_enable_downsample = true;
  EXPECT_EQ(p.downsample(), 1u);
}

TEST(Pipeline, MapFilteringDoesNotDependOnFragmentation) {
  std::string dir = (std::filesystem::temp_directory_path() / "super_lio_test_XXXXXX").string();
  ASSERT_NE(mkdtemp(dir.data()), nullptr);
  g_save_map_dir = dir;
  g_save_map = true;
  g_map_ds_size = .5f;
  g_map_name = "map.pcd";
  // The production initializer snapshots the output filename.
  for (bool filter : {false, true}) {
    g_if_filter = filter;
    for (int interval : {-1, 1}) {
      g_pcd_save_interval = interval;
      Pipeline().save();
      PointCloudType loaded;
      ASSERT_EQ(pcl::io::loadPCDFile<PointType>(dir + "/map.pcd", loaded), 0);
      EXPECT_EQ(loaded.size(), filter ? 1u : 2u);
    }
  }
  std::filesystem::remove_all(dir);
}
}  // namespace
