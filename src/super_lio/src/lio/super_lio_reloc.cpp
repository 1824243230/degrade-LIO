#include "super_lio/lio/super_lio_reloc.h"

#include <cmath>
#include <filesystem>
#include <stdexcept>

#include <pcl/filters/filter.h>
#include <pcl/registration/icp.h>
#include <pcl/registration/ndt.h>

using namespace BASIC;

namespace LI2Sup {
namespace {

bool registerScans(const PointCloudType& observations, const CloudPtr& target,
                   Eigen::Matrix4f& pose) {
  if (observations.empty() || !pose.allFinite()) return false;
  CloudPtr source(new PointCloudType());
  pcl::transformPointCloud(observations, *source, g_lidar_imu.matrix().cast<float>());

  pcl::NormalDistributionsTransform<PointType, PointType> ndt;
  ndt.setTransformationEpsilon(1e-4);
  ndt.setEuclideanFitnessEpsilon(1e-4);
  ndt.setMaximumIterations(25);
  ndt.setResolution(1.0);
  ndt.setInputTarget(target);
  ndt.setInputSource(source);
  PointCloudType aligned;
  ndt.align(aligned, pose);
  const auto coarse = ndt.getFinalTransformation();
  if (!coarse.allFinite()) return false;

  pcl::IterativeClosestPoint<PointType, PointType> icp;
  icp.setMaxCorrespondenceDistance(4.0);
  icp.setMaximumIterations(40);
  icp.setTransformationEpsilon(1e-4);
  icp.setEuclideanFitnessEpsilon(1e-4);
  icp.setRANSACIterations(0);
  icp.setInputTarget(target);
  icp.setInputSource(source);
  icp.align(aligned, coarse);
  const auto result = icp.getFinalTransformation();
  if (!icp.hasConverged() || !result.allFinite()) return false;
  const double score = icp.getFitnessScore();
  LOG(INFO) << "Relocation ICP fitness score " << score;
  if (!std::isfinite(score) || score > 1.5) return false;
  pose = result;
  return true;
}

}  // namespace

void SuperLIOReLoc::init() {
  if (g_frontend.corridor_tau_s > 0.)
    throw std::invalid_argument("Corridor output correction requires mapping mode");
  if (!(g_gravity_norm > 0.) || !std::isfinite(g_gravity_norm))
    throw std::invalid_argument("Relocation requires a positive finite gravity norm");

  SuperLIO::init();
  resetRegistration();
  update_delay_ = 100;

  const double radians = M_PI / 180.;
  const auto rotation = Eigen::AngleAxisd(g_init_yaw * radians, Eigen::Vector3d::UnitZ()) *
                        Eigen::AngleAxisd(g_init_pitch * radians, Eigen::Vector3d::UnitY()) *
                        Eigen::AngleAxisd(g_init_roll * radians, Eigen::Vector3d::UnitX());
  const M3 R = rotation.toRotationMatrix().cast<scalar>();
  initial_pose_ = SE3(R, V3(g_init_px, g_init_py, g_init_pz));

  // Keep the input PCD separate from both the save buffer and its destination.
  const std::filesystem::path name(g_map_name);
  output_map_name_ = (name.parent_path() / ("relocated_" + name.filename().string())).string();
  const auto path = (std::filesystem::path(g_save_map_dir) / name).string();
  reference_map_.reset(new PointCloudType());
  if (pcl::io::loadPCDFile<PointType>(path, *reference_map_) != 0)
    throw std::runtime_error("Cannot initialize relocation from " + path);
  std::vector<int> indices;
  pcl::removeNaNFromPointCloud(*reference_map_, *reference_map_, indices);
  if (reference_map_->empty()) throw std::runtime_error("Empty relocation map " + path);

  VV3 points;
  points.reserve(reference_map_->size());
  for (const auto& point : *reference_map_) points.emplace_back(point.x, point.y, point.z);
  ivox_->insert(points);
  LOG(INFO) << "Loaded " << points.size() << " relocation points from " << path;
  data_wrapper_->set_global_map(reference_map_);
  data_wrapper_->set_initial_data(initial_pose_, new_initial_pose_);
}

void SuperLIOReLoc::resetRegistration() {
  new_initial_pose_ = false;
  init_frames_ = 0;
  init_observations_.clear();
  imu_count_ = 0;
  mean_gyro_.setZero();
  mean_acce_.setZero();
}

bool SuperLIOReLoc::kf_init() {
  if (new_initial_pose_) {
    resetRegistration();
    return false;
  }

  constexpr int kInitFrames = 10;
  if (init_frames_ < kInitFrames) {
    for (const auto& p : *measures_.lidar.pc) {
      PointType point;
      point.getVector3fMap() = p.getVector3fMap();
      point.intensity = p.intensity;
      init_observations_.push_back(point);
    }
    ++init_frames_;
  }
  for (const auto& imu : measures_.imu) {
    ++imu_count_;
    mean_gyro_ += (imu.gyr - mean_gyro_) / imu_count_;
    mean_acce_ += (imu.acc - mean_acce_) / imu_count_;
  }
  if (imu_count_ < 20 || init_frames_ < kInitFrames) return false;

  const scalar norm = mean_acce_.norm();
  if (!std::isfinite(norm) || norm <= 1e-6 || !mean_gyro_.allFinite()) {
    LOG(WARNING) << "Invalid IMU means, restarting relocation";
    resetRegistration();
    return false;
  }

  // Level the IMU using gravity while retaining the heading of the supplied pose.
  const M3 level = Quat::FromTwoVectors(mean_acce_, V3::UnitZ()).toRotationMatrix();
  const scalar yaw = std::atan2(level(1, 0), level(0, 0));
  const M3 tilt = Eigen::AngleAxis<scalar>(-yaw, V3::UnitZ()) * level;
  Eigen::Matrix4f pose = initial_pose_.matrix().cast<float>();
  if (g_kf_align_gravity) pose.topLeftCorner<3, 3>() = (initial_pose_.R_ * tilt).cast<float>();
  if (!registerScans(init_observations_, reference_map_, pose)) {
    LOG(WARNING) << "Registration failed, restarting relocation";
    resetRegistration();
    return false;
  }

  V3 gravity(0, 0, -g_gravity_norm);
  if (!g_kf_align_gravity)
    gravity = pose.topLeftCorner<3, 3>() * (-mean_acce_ * (g_gravity_norm / norm));
  kf_->SetInitialConditions(kfOptions(), mean_gyro_, V3::Zero(), g_gravity_norm / norm, gravity);
  auto state = kf_->GetSysState();
  state.R = SO3(pose.topLeftCorner<3, 3>().cast<scalar>());
  state.p = pose.topRightCorner<3, 1>().cast<scalar>();
  state.timestamp = -1.;  // stateWaitMapInit anchors the next synchronized scan.
  kf_->SetX(state);
  sys_init_pose_ = kf_->GetSE3();

  data_wrapper_->set_initial_data(initial_pose_, new_initial_pose_, true);
  reference_map_.reset();
  init_observations_ = PointCloudType();
  return true;
}

void SuperLIOReLoc::UpdateMap() {
  if (!g_update_map) return;
  if (update_delay_ > 0) {
    --update_delay_;
    return;
  }
  SuperLIO::UpdateMap();
}

}  // namespace LI2Sup
