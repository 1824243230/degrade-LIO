#pragma once

#include <atomic>
#include <iostream>
#include <memory>

#include <Eigen/Core>
#include <kiss_matcher/points/fast_floor.hpp>
#include <kiss_matcher/points/point_cloud.hpp>
#include <kiss_matcher/points/traits.hpp>
#include <kiss_matcher/points/vector3i_hash.hpp>
#include <tbb/blocked_range.h>
#include <tbb/parallel_for.h>
#include <tbb/parallel_sort.h>

namespace kiss_matcher {

/**
 * @brief Voxel grid downsampling with TBB backend.
 * @note Each complete voxel is reduced by one task, in sorted key/index order.
 * @param points     Input points
 * @param leaf_size  Downsampling resolution
 * @return           Downsampled points
 */
template <typename InputPointCloud, typename OutputPointCloud = InputPointCloud>
std::shared_ptr<OutputPointCloud> VoxelgridSampling(const InputPointCloud& points,
                                                    const double leaf_size) {
  if (traits::size(points) == 0) {
    return std::make_shared<OutputPointCloud>();
  }

  const double inv_leaf_size = 1.0 / leaf_size;

  constexpr std::uint64_t invalid_coord = std::numeric_limits<std::uint64_t>::max();
  constexpr int coord_bit_size          = 21;
  constexpr size_t coord_bit_mask       = (1 << 21) - 1;
  constexpr int coord_offset            = 1 << (coord_bit_size - 1);

  std::vector<std::pair<std::uint64_t, size_t>> coord_pt(traits::size(points));
  tbb::parallel_for(
      tbb::blocked_range<size_t>(0, traits::size(points), 64),
      [&](const tbb::blocked_range<size_t>& range) {
        for (size_t i = range.begin(); i != range.end(); i++) {
          const Eigen::Array4i coord =
              fast_floor(traits::point(points, i) * inv_leaf_size) + coord_offset;
          if ((coord < 0).any() || (coord > coord_bit_mask).any()) {
            std::cerr << "warning: voxel coord is out of range!!" << std::endl;
            coord_pt[i] = {invalid_coord, i};
            continue;
          }

          const std::uint64_t bits =
              (static_cast<std::uint64_t>(coord[0] & coord_bit_mask) << (coord_bit_size * 0)) |
              (static_cast<std::uint64_t>(coord[1] & coord_bit_mask) << (coord_bit_size * 1)) |
              (static_cast<std::uint64_t>(coord[2] & coord_bit_mask) << (coord_bit_size * 2));
          coord_pt[i] = {bits, i};
        }
      });

  tbb::parallel_sort(coord_pt,
                     [](const auto& lhs, const auto& rhs) { return lhs < rhs; });

  auto downsampled = std::make_shared<OutputPointCloud>();
  std::vector<size_t> starts;
  size_t valid=0;
  while(valid<coord_pt.size() && coord_pt[valid].first!=invalid_coord) {
    if(valid==0 || coord_pt[valid].first!=coord_pt[valid-1].first) starts.push_back(valid);
    ++valid;
  }
  const size_t count=starts.size();starts.push_back(valid);
  traits::resize(*downsampled,count);
  tbb::parallel_for(tbb::blocked_range<size_t>(0,count),[&](const auto& range) {
    for(size_t voxel=range.begin();voxel<range.end();++voxel) {
      Eigen::Vector4d sum=Eigen::Vector4d::Zero();
      for(size_t i=starts[voxel];i<starts[voxel+1];++i) sum+=traits::point(points,coord_pt[i].second);
      traits::set_point(*downsampled,voxel,sum/sum.w());
    }
  });

  return downsampled;
}

inline std::vector<Eigen::Vector3f> VoxelgridSampling(const std::vector<Eigen::Vector3f>& points,
                                                      const double leaf_size) {
  if (points.empty()) {
    return {};
  }

  size_t num_raw_points      = points.size();
  const double inv_leaf_size = 1.0 / leaf_size;

  constexpr std::uint64_t invalid_coord = std::numeric_limits<std::uint64_t>::max();
  constexpr int coord_bit_size          = 21;
  constexpr size_t coord_bit_mask       = (1 << 21) - 1;
  constexpr int coord_offset            = 1 << (coord_bit_size - 1);

  std::vector<std::pair<std::uint64_t, size_t>> coord_pt(num_raw_points);
  tbb::parallel_for(
      tbb::blocked_range<size_t>(0, num_raw_points, 64),
      [&](const tbb::blocked_range<size_t>& range) {
        for (size_t i = range.begin(); i != range.end(); i++) {
          const Eigen::Array3i coord =
              fast_floor_vector3f(points[i] * inv_leaf_size) + coord_offset;
          if ((coord < 0).any() || (coord > coord_bit_mask).any()) {
            std::cerr << "warning: voxel coord is out of range!!" << std::endl;
            coord_pt[i] = {invalid_coord, i};
            continue;
          }

          const std::uint64_t bits =
              (static_cast<std::uint64_t>(coord[0] & coord_bit_mask) << (coord_bit_size * 0)) |
              (static_cast<std::uint64_t>(coord[1] & coord_bit_mask) << (coord_bit_size * 1)) |
              (static_cast<std::uint64_t>(coord[2] & coord_bit_mask) << (coord_bit_size * 2));
          coord_pt[i] = {bits, i};
        }
      });

  tbb::parallel_sort(coord_pt,
                     [](const auto& lhs, const auto& rhs) { return lhs < rhs; });

  // Partition by voxel boundaries, not fixed point blocks: one voxel may
  // contain more than a task's grain size and must still have one centroid.
  std::vector<size_t> starts;
  size_t valid=0;
  while(valid<coord_pt.size() && coord_pt[valid].first!=invalid_coord) {
    if(valid==0 || coord_pt[valid].first!=coord_pt[valid-1].first) starts.push_back(valid);
    ++valid;
  }
  const size_t count=starts.size();starts.push_back(valid);
  std::vector<Eigen::Vector3f> downsampled(count);
  tbb::parallel_for(tbb::blocked_range<size_t>(0,count),[&](const auto& range) {
    for(size_t voxel=range.begin();voxel<range.end();++voxel) {
      Eigen::Vector3d sum=Eigen::Vector3d::Zero();
      for(size_t i=starts[voxel];i<starts[voxel+1];++i) sum+=points[coord_pt[i].second].cast<double>();
      downsampled[voxel]=(sum/double(starts[voxel+1]-starts[voxel])).cast<float>();
    }
  });

  return downsampled;
}

}  // namespace kiss_matcher
