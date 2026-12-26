
#include "super_lio/lio/super_lio.h"
#include "super_lio/lio/scan_matching.h"
#include "super_lio/lio/corridor_odometry.h"
#include "super_lio/common/pcd_io.h"

#include <cstdlib>
#include <tbb/parallel_for.h>
#include <tbb/parallel_invoke.h>
#include <tbb/blocked_range.h>
#include <tbb/concurrent_vector.h>
#include <tbb/enumerable_thread_specific.h>


using namespace BASIC;

namespace LI2Sup{

inline bool calc_plane_coeff(const int N, const std::array<V3, 5>& points, std::array<double, 4>& abcd)
{
  Eigen::Vector3d normvec;
  if (N == 5) {
    Eigen::Matrix<double, 5, 3> A;
    Eigen::Matrix<double, 5, 1> b;
    for (int j = 0; j < 5; j++) {
      A.row(j) = points[j].cast<double>();
      b(j) = -1.0;
    }
    normvec = A.colPivHouseholderQr().solve(b);
  }
  else {
    Eigen::Matrix<double, 4, 3> A;
    Eigen::Matrix<double, 4, 1> b;

    for (int j = 0; j < N; j++) {
      A.row(j) = points[j].cast<double>();
      b(j) = -1.0;
    }
    normvec = A.colPivHouseholderQr().solve(b);
  }

  double n = normvec.norm();
  if (n < 1e-6f) return false;

  abcd[3] = 1.0 / n;
  normvec *= abcd[3];
  abcd[0] = normvec[0];
  abcd[1] = normvec[1];
  abcd[2] = normvec[2];
  
  for (int i = 0; i < N; ++i) {
    const V3& p = points[i];
    auto dist = abcd[0] * p(0) + abcd[1] * p(1) + abcd[2] * p(2) + abcd[3];
    if (std::abs(dist) > 0.1) return false;
  }
  return true;
}


inline bool compute_error(
  const std::array<double, 4>& abcd, const V3& point, 
  const float length, scalar& error)
{
  error = abcd[0] * point[0] + abcd[1] * point[1] + abcd[2] * point[2] + abcd[3];
  return length > 81 * error * error;
}


void SuperLIO::init(){
  ivox_.reset(new OctVoxMapType(OctVoxMapType::Options{g_ivox_resolution, g_ivox_capacity}));
  kf_.reset(new ESKF());
  data_wrapper_->setESKF(kf_);
  
  scan_undistort_full_.reset(new PointCloudType());
  ds_undistort_.reset(new PointCloudType());
  world_pc_.reset(new PointCloudType());
  publish_countdown_ = 0;
  pending_scans_ = fragment_count_ = 0;
  fragment_dir_.clear();
  output_map_name_ = g_map_name;
  point_map_.reset();

  if(g_save_map){
    point_map_.reset(new PointCloudType());
  }
  
  points_world_v3_.reserve(21000);
  if (g_enable_downsample) voxel_grid_fliter_.setLeafSize(g_voxel_fliter_size);
  voxel_grid_fliter_.setPclAlignedClosest(g_frontend.pcl_aligned_closest);
  imu_count_ = 0;
  mean_gyro_.setZero();
  mean_acce_.setZero();
  if (g_frontend.stationary_init) {
    stationary_init_.configure(g_frontend.stationary_duration, g_frontend.stationary_gyro_max,
                               g_frontend.stationary_acc_std, g_gravity_norm);
  }
  frame_num_ = 0;
  corridor_geometry_.reset();
  corridor_odometry_.reset();
  correction_frozen_ = false;
  data_wrapper_->setWorldFromLocal(SE3());

  state_fn_ = &SuperLIO::stateWaitKFInit;

  LOG(INFO) << GREEN << " ---> [SuperLIO]: initialized." << RESET;
}


void SuperLIO::stateWaitKFInit()
{
  if (kf_init()) {
    state_fn_ = &SuperLIO::stateWaitMapInit;
    LOG(INFO) << GREEN << " ---> [SuperLIO]: KF init done" << RESET;
  }
}

void SuperLIO::stateWaitMapInit()
{
  if (map_init()) {
    // Anchor both predictors to a real measurement or the interpolated
    // boundary, never to the stale sample preceding initial map construction.
    kf_->SetImuAnchor(measures_.scan_end_imu.value_or(measures_.imu.back()));
    kf_->init_ = true;
    if (data_wrapper_) data_wrapper_->replayPendingImu();
    state_fn_ = &SuperLIO::stateProcess;
    LOG(INFO) << GREEN << " ---> [SuperLIO]: Map init done" << RESET;
  }
}

void SuperLIO::process(){
  if(!data_wrapper_->sync_measure(measures_)){
    return;
  }
  (this->*state_fn_)();
}


ESKF::Options SuperLIO::kfOptions() const {
  ESKF::Options options;
  options.gyro_var_ = g_imu_ng;
  options.acce_var_ = g_imu_na;
  options.bias_gyro_var_ = g_imu_nbg;
  options.bias_acce_var_ = g_imu_nba;
  options.num_iterations_ = g_kf_max_iterations;
  options.quit_eps_ = g_kf_quit_eps;
  return options;
}

bool SuperLIO::kf_init(){
  if (measures_.imu.empty()) return false;
  if (g_frontend.stationary_init) {
    if (!stationary_init_.update(measures_.imu, mean_gyro_, mean_acce_)) return false;
    LOG(INFO) << "Stationary IMU initial gyro bias (rad/s): " << mean_gyro_.transpose();
  } else {
    for (const auto& imu : measures_.imu) {
      ++imu_count_;
      mean_gyro_ += (imu.gyr - mean_gyro_) / imu_count_;
      mean_acce_ += (imu.acc - mean_acce_) / imu_count_;
    }
    if (imu_count_ < 50 || !(mean_acce_.norm() > 1e-6)) return false;
  }

  const V3 gravity = - mean_acce_ * g_gravity_norm / mean_acce_.norm();
  V3 ref_gravity(0, 0, - g_gravity_norm);
  M3 rot = g_lidar_robo_yaw;
  if (g_kf_align_gravity) {
    const M3 level = Quat::FromTwoVectors(gravity, ref_gravity).toRotationMatrix();
    const double yaw = std::atan2(level(1, 0), level(0, 0));
    const M3 undo_yaw = Eigen::AngleAxis<scalar>(-yaw, V3::UnitZ()).toRotationMatrix();
    rot = g_lidar_robo_yaw * undo_yaw * level;
  } else {
    ref_gravity = rot * gravity;
  }

  float imu_scale = g_gravity_norm / mean_acce_.norm();
  if (g_frontend.corridor_tau_s > 0.) {
    corridor_odometry_ = std::make_shared<CorridorOdometry>();
    corridor_odometry_->initialize(mean_gyro_, g_gravity_norm, imu_scale,
                                   g_frontend.corridor_tau_s, g_max_correction_per_meter);
  }
  kf_->SetInitialConditions(kfOptions(), mean_gyro_, V3::Zero(), imu_scale, ref_gravity);
  auto state = kf_->GetSysState();
  state.R = SO3(rot);
  state.p = g_odom_robo.t_;        // By default, the robot frame is used as the reference origin.
  state.timestamp = measures_.imu.back().secs;
  kf_->SetX(state);
  sys_init_pose_ = kf_->GetSE3();
  return true;
}


bool SuperLIO::map_init(){
  frame_num_++;

  std::size_t ptsize = measures_.lidar.pc->size();
  points_world_v3_.resize(ptsize);

  const SE3 transform = sys_init_pose_ * g_lidar_imu;

  tbb::parallel_for(
    tbb::blocked_range<size_t>(0, ptsize),
    [&](const tbb::blocked_range<size_t>& r) {
      for (size_t idx = r.begin(); idx < r.end(); ++idx) {
        auto& point_pcl = measures_.lidar.pc->points[idx];
        V3 point_body(point_pcl.x, point_pcl.y, point_pcl.z);
        points_world_v3_[idx] = transform * point_body;
      }
    }
  );

  ivox_->insert(points_world_v3_);

  // 20 Hz for 1.0 seconds. Integral coverage area > 70%
  if(frame_num_ > 3){
    g_flg_map_init = false;
    return true;
  }
  return false;
}


void SuperLIO::stateProcess(){
  if (measures_.hasImuGap(kf_->GetTime())) {
    // No trustworthy motion model spans an outage. Drop the affected scan
    // and resume integration at its boundary, preserving the last pose.
    kf_->SetImuAnchor(measures_.scan_end_imu.value_or(measures_.imu.back()));
    data_wrapper_->replayPendingImu();
    if (corridor_odometry_) correction_frozen_ = true;
    map_allowed_ = false;
    LOG(WARNING) << "IMU gap over 200 ms. Skipped scan and reset integration time.";
    return;
  }
  frame_num_++;
  if(g_time_eva){
    time_record_.Evaluate([this](){Propagation_Undistort();}, "[Undistort]");
    time_record_.Evaluate([this]() { DownSample(); }, "[DownSample]");
    time_record_.Evaluate([this]() { Observe(); }, "[Observe]");
  }else{
    Propagation_Undistort();
    DownSample();
    Observe();
  }
  data_wrapper_->replayPendingImu();
  output_state_ = kf_->GetNavState();
  if (corridor_odometry_) {
    if (!correction_frozen_ &&
        !corridor_odometry_->update(kf_->GetSysState(), measures_.imu, output_state_)) {
      // The accumulated gyro trajectory cannot bridge missing data. Keep the
      // last frame transform so local tracking can continue without a jump.
      correction_frozen_ = true;
      map_allowed_ = false;
      LOG(WARNING) << "Invalid pose or IMU gap. Holding the last corridor correction until restart.";
    }
    const auto& transform = corridor_odometry_->worldFromLocal();
    if (correction_frozen_) {
      output_state_.p = transform * output_state_.p;
      output_state_.R = SO3(transform.R_ * output_state_.R.R_);
      output_state_.v = transform.R_ * output_state_.v;
    }
    data_wrapper_->setWorldFromLocal(transform);
  }
  if (map_allowed_) {
    if (g_time_eva) time_record_.Evaluate([this]() { UpdateMap(); }, "[UpdateMap]");
    else UpdateMap();
  }
  transformed_source_ = nullptr;
  Output();
  if (map_allowed_ && g_save_map) cacheMapScan();
}


const CloudPtr& SuperLIO::worldCloud(bool dense) {
  const auto& source = dense ? scan_undistort_full_ : ds_undistort_;
  if (source.get() != transformed_source_) {
    pcl::transformPointCloud(*source, *world_pc_, output_state_.GetSE3().matrix());
    transformed_source_ = source.get();
  }
  return world_pc_;
}

void SuperLIO::cacheMapScan() {
  worldCloud(!g_if_filter);
  if (world_pc_->empty()) return;
  *point_map_ += *world_pc_;
  ++pending_scans_;
  if (g_pcd_save_interval > 0 && pending_scans_ >= g_pcd_save_interval)
    saveMapFragment();
}


void SuperLIO::saveMapFragment() {
  if (!pending_scans_) return;
  if (fragment_dir_.empty()) {
    // Never clear a user-specified directory or merge fragments from another run.
    const auto parent = std::filesystem::path(g_save_map_dir) / "PCD";
    std::filesystem::create_directories(parent);
    std::string pattern = (parent / "run_XXXXXX").string();
    if (!mkdtemp(pattern.data()))
      throw std::runtime_error("Cannot create fragment directory in " + parent.string());
    fragment_dir_ = pattern;
  }
  const auto path = fragment_dir_ / ("scans_" + std::to_string(fragment_count_) + ".pcd");
  if (pcl::io::savePCDFileBinary(path.string(), *point_map_) != 0)
    throw std::runtime_error("Failed to save map fragment " + path.string());
  ++fragment_count_;
  pending_scans_ = 0;
  point_map_->clear();
}


void SuperLIO::saveFinalMap(const CloudPtr& points) {
  PointCloudType filtered;
  if (g_if_filter) {
    pcl::VoxelGrid<PointType> filter;
    filter.setLeafSize(g_map_ds_size, g_map_ds_size, g_map_ds_size);
    filter.setInputCloud(points);
    filter.filter(filtered);
  }
  const auto& cloud = g_if_filter ? filtered : *points;
  const auto path = std::filesystem::path(g_save_map_dir) / output_map_name_;
  savePcdAtomic(path, cloud);
  LOG(INFO) << "Final map saved to: " << path.string();
  LOG(INFO) << "Final map size: " << cloud.size();
}

void SuperLIO::saveMap() {
  if (!g_save_map || (!pending_scans_ && !fragment_count_)) return;
  if (g_pcd_save_interval <= 0) {
    saveFinalMap(point_map_);
    return;
  }
  saveMapFragment();
  CloudPtr merged(new PointCloudType());
  PointCloudType fragment;
  for (int i = 0; i < fragment_count_; ++i) {
    const auto path = fragment_dir_ / ("scans_" + std::to_string(i) + ".pcd");
    if (pcl::io::loadPCDFile<PointType>(path.string(), fragment) != 0)
      throw std::runtime_error("Failed to load map fragment " + path.string());
    *merged += fragment;
  }
  saveFinalMap(merged);
}

void SuperLIO::Propagation_Undistort(){
  propagate_states_.clear();
  propagate_states_.emplace_back(kf_->GetDynamicState());
  kf_->SetObsTime(measures_.lidar.end_time);
  const auto propagate = [this](const IMUData& imu) {
    if (kf_->Predict(imu) && kf_->GetTime() > propagate_states_.back().time)
      propagate_states_.emplace_back(kf_->GetDynamicState());
  };
  for (const auto& imu : measures_.imu) propagate(imu);
  if (measures_.scan_end_imu) propagate(*measures_.scan_end_imu);

  const double start_time = measures_.lidar.start_time;
  auto& raw_pc = measures_.lidar.pc;

  std::size_t ptsize = raw_pc->points.size();
  scan_undistort_full_->resize(ptsize); 

  tbb::parallel_for(
  tbb::blocked_range<size_t>(0, ptsize),
  [&](const tbb::blocked_range<size_t>& r) {
    for (size_t idx = r.begin(); idx < r.end(); ++idx) {
      auto& pt_full = scan_undistort_full_->points[idx];
      const auto& pt = raw_pc->points[idx];
      pt_full.intensity = pt.intensity;
      const V3 point_imu = g_lidar_imu * V3(pt.x, pt.y, pt.z);
      const V3 eigen_point = deskewPoint(propagate_states_, start_time + pt.offset_time, point_imu);
      pt_full.x = eigen_point[0];
      pt_full.y = eigen_point[1];
      pt_full.z = eigen_point[2];
    }
  });
}


void SuperLIO::DownSample(){
  const auto downsample = [this] {
    if (!g_enable_downsample) {
      ds_undistort_ = scan_undistort_full_;
      return;
    }
    if (ds_undistort_ == scan_undistort_full_) ds_undistort_.reset(new PointCloudType);
    voxel_grid_fliter_.setInputCloud(scan_undistort_full_);
    voxel_grid_fliter_.filter(ds_undistort_);
  };
  if (g_frontend.normal_weight > 0.) {
    // Both consumers read the same immutable scan and write separate buffers.
    tbb::parallel_invoke(downsample, [this] {
      scan_normals_.extract(*scan_undistort_full_, g_frontend.normal_voxel_size_m,
                            g_frontend.min_plane_spread_ratio);
    });
  } else {
    downsample();
  }
}


struct ThreadACC{
  M6d HTVH = M6d::Zero();
  V6d HTVr = V6d::Zero();
  ThreadACC(): HTVH(M6d::Zero()), HTVr(V6d::Zero()) {}
};


void SuperLIO::observeNormals(const SE3& pose, M6d& information, V6d& rhs) {
  const M3d world_to_body = pose.R_.transpose().cast<double>();
  M3d rotation_info = M3d::Zero();
  V3d rotation_rhs = V3d::Zero();
  normal_matches_ = 0;
  for (const ScanPlane& plane : scan_normals_.planes()) {
    const V3 center = pose * V3(plane.center.cast<float>());
    std::array<double, 4> abcd;
    if (!ivox_->fitAdaptivePlane(center, g_frontend.min_plane_spread_ratio, abcd)) continue;
    const Eigen::Map<const V3d> m(abcd.data());
    const double distance = m.dot(center.cast<double>()) + abcd[3];
    if (distance * distance > 9. * kPlaneVariance) continue;
    const V3d body_normal = (world_to_body * m).normalized();
    if (addNormalConstraint(plane, body_normal, g_frontend.normal_weight, rotation_info, rotation_rhs))
      ++normal_matches_;
  }
  information.topLeftCorner<3, 3>() += rotation_info;
  rhs.head<3>() += rotation_rhs;
}

void SuperLIO::Observe(){
  size_t ptsize = ds_undistort_->size();
  
  points_body_v3_.resize(ptsize);
  lengths_.resize(ptsize);
  abcd_vec_.resize(ptsize);
  effect_knn_idxs_.resize(ptsize);
  effect_mask_.resize(ptsize);
  effect_knn_mask_.resize(ptsize);
  plane_valid_.resize(ptsize);
  const bool selective = g_frontend.selective_reassoc;
  const bool analyze = g_frontend.corridor_mode != "off";
  const bool project = g_frontend.corridor_mode == "project";
  const SE3 prediction = kf_->GetSE3();
  map_allowed_ = true;
  const bool use_normals = g_frontend.normal_weight > 0.;
  const double range_variance = g_frontend.range_std_m * g_frontend.range_std_m;
  const double beam_sin = std::sin(g_frontend.beam_std_deg * M_PI / 180.);
  normal_matches_ = 0;

  effect_knn_num_ = ptsize;
  std::iota(effect_knn_idxs_.begin(), effect_knn_idxs_.begin() + ptsize, 0);

  for(size_t i = 0; i < ptsize; ++i){
    const auto& point_body_pcl = ds_undistort_->points[i];
    points_body_v3_[i] = V3(point_body_pcl.x, point_body_pcl.y, point_body_pcl.z);
    lengths_[i] = points_body_v3_[i].norm();
  }

  ivox_->reset_max_group();
  int iter_num = 0;

  // The monitor needs only the final linearization. Reuse its masks and
  // normals with the same rotation used to form the measurement Jacobians.
  M3d last_linearization = M3d::Identity();
  const auto analyzeGeometry = [&](const M3d& R_transpose) -> const CorridorGeometry::Result& {
    corridor_geometry_.begin();
    for (size_t i = 0; i < effect_knn_num_; ++i) {
      const int idx = effect_knn_idxs_[i];
      if (!effect_mask_[idx]) continue;
      const V3d point = points_body_v3_[idx].cast<double>();
      const V3d normal = Eigen::Map<const V3d>(abcd_vec_[idx].data());
      const V3d body_normal = R_transpose * normal;
      V6d jacobian;
      jacobian << point.cross(body_normal), normal;
      corridor_geometry_.add(point, body_normal, jacobian);
    }
    return corridor_geometry_.analyze();
  };

  const bool accepted = kf_->UpdateObserve([&](const ESKF::KFState &kf_state, M6 &HTVH, V6 &HTVr) {
    const SE3 pose = kf_state.pose;
    const bool search_all = selective ? iter_num == 0 : !kf_state.need_converge;
    const bool retry = selective && iter_num == 1;
    const M3d R_transpose = (pose.R_.transpose()).cast<double>();

    tbb::enumerable_thread_specific<ThreadACC> tls_acc;

    tbb::parallel_for(
      tbb::blocked_range<size_t>(0, effect_knn_num_),
      [&](const tbb::blocked_range<size_t>& r) {
        KNNHeapType top_K;
        auto& local_acc = tls_acc.local();
        for (size_t r_s = r.begin(); r_s < r.end(); ++r_s) {
          int idx = effect_knn_idxs_[r_s];
          V3& point_body = points_body_v3_[idx];
          V3 point_world = pose * point_body;

          if (search_all || (retry && refreshPlane(prediction * point_body, point_world,
                                                   g_ivox_resolution, plane_valid_[idx], abcd_vec_[idx]))) {
            if (g_frontend.adaptive_support) {
              plane_valid_[idx] = ivox_->fitAdaptivePlane(
                  point_world, g_frontend.min_plane_spread_ratio, abcd_vec_[idx]);
              effect_knn_mask_[idx] = plane_valid_[idx];
            } else {
              top_K.reset();
              ivox_->getTopK(point_world, top_K);
              effect_knn_mask_[idx] = top_K.count >= 4;
              plane_valid_[idx] = effect_knn_mask_[idx] &&
                  calc_plane_coeff(top_K.count, top_K.points_, abcd_vec_[idx]);
            }
          }

          effect_mask_[idx] = plane_valid_[idx];
          if (!plane_valid_[idx]) continue;
          auto& abcd = abcd_vec_[idx];
          scalar error;
          effect_mask_[idx] = compute_error(abcd, point_world, lengths_[idx], error);
          if(!effect_mask_[idx]) continue;
          
          {
            V3d normvec(abcd[0], abcd[1], abcd[2]);
            V3d nb = R_transpose * normvec;
            V3d point_body_d = point_body.cast<double>();
            V6d J;
            J.head<3>() = point_body_d.cross(nb);
            J.tail<3>() = normvec;
      
            const double w = planePrecision(point_body_d - g_lidar_imu.t_.cast<double>(),
                                            nb, g_frontend.grazing_noise_m,
                                            range_variance, beam_sin * beam_sin);
            local_acc.HTVH += J * w * J.transpose();
            local_acc.HTVr -= J * w * error;
          }
        }
    });

    M6d sum_HTVH = M6d::Zero();
    V6d sum_HTVr = V6d::Zero();
    for(const auto& local_acc : tls_acc){
      sum_HTVH += local_acc.HTVH;
      sum_HTVr += local_acc.HTVr;
    }
    // Compute normal residuals at this linearization. They cannot make a
    // weak translation observable, so keep them out of the geometry test.
    if (use_normals) observeNormals(pose, sum_HTVH, sum_HTVr);
    if (project) {
      // Project both sides before the ESKF adds its prior.
      const auto& geometry = analyzeGeometry(R_transpose);
      map_allowed_ = geometry.valid;
      if (!geometry.valid) {
        // Without independent support, propagate only and keep the map intact.
        sum_HTVH.setZero();
        sum_HTVr.setZero();
      } else if (geometry.weak_translation || geometry.weak_rotation) {
        V6d delta;
        delta << SO3(prediction.R_.transpose() * pose.R_).log_vee().cast<double>(),
                 (pose.t_ - prediction.t_).cast<double>();
        corridor_geometry_.project(sum_HTVH, sum_HTVr, delta);
      }
    } else if (analyze) {
      last_linearization = R_transpose;
    }
    HTVH = sum_HTVH.cast<scalar>();
    HTVr = sum_HTVr.cast<scalar>();

    // A failed first association can still succeed after the first correction.
    if (!selective && search_all) {
      size_t count = 0;
      for (size_t i = 0; i < effect_knn_num_; ++i) {
        const int idx = effect_knn_idxs_[i];
        if (effect_knn_mask_[idx]) effect_knn_idxs_[count++] = idx;
      }
      effect_knn_num_ = count;
    }
    ++iter_num;
  });
  if (!accepted) {
    map_allowed_ = false;
    LOG(WARNING) << "Invalid LiDAR update. Keeping IMU prediction and skipping map insertion.";
    return;
  }

  if (use_normals) {
    LOG_EVERY_N(INFO, 100) << "VNC planes=" << scan_normals_.planes().size()
                           << " matched=" << normal_matches_;
  }
  if (analyze) {
    if (!project) analyzeGeometry(last_linearization);
    corridor_geometry_.commit();
    const auto& geometry = corridor_geometry_.result();
    LOG_EVERY_N(INFO, 100) << "LiDAR surface patches=" << geometry.patches
        << " valid=" << geometry.valid << " weak translation=" << geometry.weak_translation
        << " weak rotation=" << geometry.weak_rotation << " spectrum=" << geometry.spectrum.transpose();
  }
}


void SuperLIO::UpdateMap() {
  const size_t ptsize = ds_undistort_->size();
  if (ptsize == 0) return;
  
  last_pose_ = kf_->GetSE3();
  points_world_v3_.resize(ptsize);
  
  const auto R = last_pose_.R_;
  const auto t = last_pose_.t_;
  
  for (size_t i = 0; i < ptsize; ++i) {
    const auto& pt = points_body_v3_[i];
    points_world_v3_[i] = R * pt + t;
  }
  
  ivox_->insert(points_world_v3_);

}


void SuperLIO::Output() {
  data_wrapper_->pub_odom(output_state_);
  // A single message keeps the deskewed IMU-frame scan paired with its pose.
  // This stream is independent of the RViz point-cloud publishing stride.
  if (map_allowed_) data_wrapper_->pub_cloud_body_pose(scan_undistort_full_, output_state_);
  if (!g_visual_map || !map_allowed_) return;
  if (publish_countdown_ > 0) {
    --publish_countdown_;
    return;
  }
  publish_countdown_ = g_pub_step - 1;
  data_wrapper_->pub_cloud_world(worldCloud(g_visual_dense), output_state_.timestamp);
}

void SuperLIO::printTimeRecord(){
  if(!g_time_eva) return;
  time_record_.PrintAll();
}

} // namespace END.
