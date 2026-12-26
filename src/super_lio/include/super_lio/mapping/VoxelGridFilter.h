
#ifndef VOXEL_GRID_CLOSEST_H
#define VOXEL_GRID_CLOSEST_H


#include <pcl/point_cloud.h>
#include <Eigen/Core>
#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>
#include <vector>

#include "super_lio/tsl/robin_hood.h"


namespace LI2Sup {


template<typename PointType>
class VoxelGridClosest {
private:
  using Point = PointType;
  using PointCloud = pcl::PointCloud<Point>;
  using CloudPtr = typename PointCloud::Ptr;

  CloudPtr cloud_;
  float voxel_size_ = 0.5f;
  float inv_voxel_size_ = 2.0f;
  bool pcl_aligned_closest_ = false;

  std::vector<Point, Eigen::aligned_allocator<Point>> points_;

public:
  VoxelGridClosest() {
    selected_.reserve(10000);
    points_.reserve(10000);
    slots_.reserve(10000);
  }

  void setLeafSize(float lx) {
    if (!(lx > 0) || !std::isfinite(lx) || !std::isfinite(1.0f / lx))
      throw std::invalid_argument("scan voxel size must be finite and positive");
    voxel_size_ = lx;
    inv_voxel_size_ = 1.0f / lx;
  }

  // PCL uses the origin as a voxel corner. The original grid centres a voxel there.
  void setPclAlignedClosest(bool enabled) { pcl_aligned_closest_ = enabled; }

  void setInputCloud(const CloudPtr& cloud) {
    cloud_ = cloud;
  }

  void filter(CloudPtr& output) {
    if (!cloud_ || !output) throw std::invalid_argument("scan filter requires input and output clouds");
    points_.clear();
    if (pcl_aligned_closest_) {
      filterClosest<true>();
    } else {
      filterClosest<false>();
    }
    output->points.swap(points_);
    output->width = output->points.size();
    output->height = 1;
    output->is_dense = true;
    output->header = cloud_->header;
  }

private:
  // Use one slot per occupied cell. A signed key per axis keeps distant
  // returns distinct even when the packed origin-centred key would wrap.
  using Cell = std::array<std::int64_t, 3>;
  struct CellHash {
    std::size_t operator()(const Cell& cell) const noexcept {
      return robin_hood::hash_bytes(cell.data(), cell.size() * sizeof(cell[0]));
    }
  };
  struct Return {
    Cell zyx;
    std::size_t source;
    double distance2;
  };
  robin_hood::unordered_flat_map<Cell, std::size_t, CellHash> slots_;
  std::vector<Return> selected_;

  template<bool PclAligned>
  void filterClosest() {
    slots_.clear();
    selected_.clear();
    constexpr float limit = -static_cast<float>(std::numeric_limits<std::int64_t>::min());
    for (std::size_t i = 0; i < cloud_->size(); ++i) {
      const auto xyz = cloud_->points[i].getVector3fMap();
      if (!xyz.allFinite()) continue;
      Eigen::Array3f cell = xyz * inv_voxel_size_;
      if constexpr (PclAligned) cell = cell.floor();
      else cell = cell.round();
      if ((cell < -limit).any() || (cell >= limit).any())
        throw std::overflow_error("scan voxel index exceeds the signed 64-bit range");

      const Cell key{static_cast<std::int64_t>(cell.z()), static_cast<std::int64_t>(cell.y()),
                     static_cast<std::int64_t>(cell.x())};
      double d2;
      if constexpr (PclAligned) {
        const Eigen::Vector3d center = (cell.cast<double>() + .5) * voxel_size_;
        d2 = (xyz.template cast<double>() - center).squaredNorm();
      } else {
        // Keep the original grid's single-precision tie behaviour.
        const Eigen::Vector3f center = cell * voxel_size_;
        d2 = (xyz - center).squaredNorm();
      }
      const auto [it, inserted] = slots_.emplace(key, selected_.size());
      if (inserted) {
        selected_.push_back({key, i, d2});
      } else {
        Return& best = selected_[it->second];
        if (d2 < best.distance2) best = {key, i, d2};  // Keep the first return on ties.
      }
    }

    // The origin-centred grid emits cells in first-encounter order.
    if constexpr (PclAligned)
      std::sort(selected_.begin(), selected_.end(),
                [](const Return& a, const Return& b) { return a.zyx < b.zyx; });
    points_.reserve(selected_.size());
    for (const Return& hit : selected_) points_.push_back(cloud_->points[hit.source]);
  }
};

}
#endif // VOXEL_GRID_CLOSEST_H
