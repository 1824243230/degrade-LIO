#pragma once

#include "basic/alias.h"
#include "super_lio/tsl/robin_hood.h"

#include <array>
#include <cstddef>
#include <vector>

namespace LI2Sup {

// Fit the current scan in the scan-end IMU frame, independently of the map.
// Each occupied voxel contributes at most one rotational measurement.
struct ScanPlane {
  Eigen::Vector3d center, normal;
  double precision;
};

class ScanNormals {
 public:
  void extract(const BASIC::PointCloudType& cloud, double voxel_size, double min_spread_ratio);
  const std::vector<ScanPlane>& planes() const { return planes_; }

 private:
  using Key = std::array<int, 3>;
  struct KeyHash {
    std::size_t operator()(const Key& key) const noexcept {
      return robin_hood::hash_bytes(key.data(), key.size() * sizeof(key[0]));
    }
  };
  struct Moments {
    Eigen::Vector3d sum = Eigen::Vector3d::Zero();
    Eigen::Matrix3d second = Eigen::Matrix3d::Zero();
    int count = 0;
  };
  robin_hood::unordered_flat_map<Key, std::size_t, KeyHash> slots_;
  std::vector<Moments> moments_;
  std::vector<ScanPlane> planes_;
};

// The map normal has already been rotated into the IMU frame. The ESKF
// uses right rotation increments, so the other three pose columns are zero.
bool addNormalConstraint(const ScanPlane& scan, const Eigen::Vector3d& map_normal_body,
                         double weight, Eigen::Matrix3d& information, Eigen::Vector3d& rhs);

}  // namespace LI2Sup
