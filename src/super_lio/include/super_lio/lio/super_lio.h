

#ifndef SUPER_LIO_H_
#define SUPER_LIO_H_

#include <queue>
#include <vector>
#include <iostream>
#include <cassert>
#include <filesystem>

#include <pcl/io/pcd_io.h>
#include <pcl/common/transforms.h>
#include <pcl/filters/voxel_grid.h>

#include "basic/alias.h"
#include "super_lio/common/ds.h"
#include "super_lio/common/timer.h"
#include "super_lio/lio/params.h"
#include "super_lio/lio/ESKF.h"
#include "super_lio/lio/corridor_geometry.h"
#include "super_lio/lio/normal_consistency.h"
#include "super_lio/lio/static_imu_init.h"
#include "super_lio/mapping/OctVoxMap.hpp"
#include "super_lio/mapping/VoxelGridFilter.h"
#include "super_lio/ros/ROSWrapper.h"

namespace LI2Sup{

class CorridorOdometry;

class SuperLIO{
public:
  SuperLIO(){};
  virtual ~SuperLIO() = default;

  void setROSWrapper(const ROSWrapper::Ptr& wrapper){
    data_wrapper_ = wrapper;
  }
  virtual void init();
  void process();
  void saveMap();
  void printTimeRecord();

protected:
  void stateWaitKFInit();
  void stateWaitMapInit();
  void stateProcess();
  virtual bool kf_init();
  ESKF::Options kfOptions() const;
  virtual bool map_init();
  void Propagation_Undistort();
  void DownSample();
  void Observe();
  void observeNormals(const BASIC::SE3& pose, BASIC::M6d& information, BASIC::V6d& rhs);
  virtual void UpdateMap();
  virtual void Output();
  const BASIC::CloudPtr& worldCloud(bool dense);
  void cacheMapScan();
  void saveMapFragment();
  void saveFinalMap(const BASIC::CloudPtr& points);

  using StateFn = void (SuperLIO::*)();
  using OctVoxMapType = OctVoxMap<BASIC::V3, BASIC::scalar>;
  using KNNHeapType = KNNHeap<5, BASIC::V3>;
  StateFn state_fn_;
  ESKF::Ptr kf_;
  OctVoxMapType::Ptr ivox_;
  VoxelGridClosest<BASIC::PointType> voxel_grid_fliter_;
  ROSWrapper::Ptr data_wrapper_;
  MeasureGroup measures_;
  
  bool flg_init_ = false;
  bool flg_first_scan_ = true;
  std::vector<DynamicState> propagate_states_;
  BASIC::CloudPtr scan_undistort_full_;
  BASIC::CloudPtr ds_undistort_;
  BASIC::CloudPtr point_map_, world_pc_;
  const BASIC::PointCloudType* transformed_source_ = nullptr;
  int publish_countdown_ = 0;
  int frame_num_ = 0;
  BASIC::SE3 sys_init_pose_;
  BASIC::SE3 last_pose_;
  StaticImuInit stationary_init_;
  int imu_count_ = 0;
  BASIC::V3 mean_gyro_ = BASIC::V3::Zero();
  BASIC::V3 mean_acce_ = BASIC::V3::Zero();
  CorridorGeometry corridor_geometry_;
  ScanNormals scan_normals_;
  std::size_t normal_matches_ = 0;
  std::shared_ptr<CorridorOdometry> corridor_odometry_;
  bool correction_frozen_ = false;
  NavState output_state_;
  bool map_allowed_ = true;

  std::size_t effect_knn_num_ = 0;
  BASIC::VV3 points_world_v3_, points_body_v3_;
  // Each parallel worker owns a distinct byte (vector<bool> would pack bits).
  std::vector<uint8_t> effect_mask_, effect_knn_mask_, plane_valid_;
  std::vector<float> lengths_;
  std::vector<int> effect_knn_idxs_;
  std::vector<std::pair<BASIC::M6, BASIC::V6>> H_R_;
  std::vector<std::array<double, 4>> abcd_vec_;
  std::filesystem::path fragment_dir_;
  std::string output_map_name_;
  int pending_scans_ = 0;
  int fragment_count_ = 0;

  Timer time_record_;
};

} // namespace END.

#endif


