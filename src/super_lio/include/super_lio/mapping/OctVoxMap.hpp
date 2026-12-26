
#ifndef OctVoxMap_HPP_
#define OctVoxMap_HPP_

#include <set>
#include <list>
#include <queue>
#include <vector>
#include <memory>
#include <cstring>
#include <iostream>
#include <execution>
#include <filesystem>
#include <unordered_map>
#include <unordered_set>
#include <array>
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <limits>
#include <stdexcept>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include "super_lio/common/pcd_io.h"

#include "super_lio/tsl/robin_map.h"
#include "super_lio/mapping/HKNN_list60_gem.h"


namespace LI2Sup{

template<int K, typename Point>
class KNNHeap {
  static_assert(K > 0 && K <= std::numeric_limits<uint8_t>::max(), "Invalid heap capacity");
public:
  KNNHeap() : count(0), worst_(0), max_dist2_(0.0f) {
    memset(dist2_, 0, sizeof(dist2_));
  }

  void reset() {
    count = 0;
    worst_ = 0;
    max_dist2_ = 0.0f;
    memset(dist2_, 0, sizeof(dist2_));
  }

  uint8_t count;
  uint8_t worst_;
  float max_dist2_;
  float dist2_[K];
  std::array<Point, K> points_;

  inline void try_insert(float dist2, const Point& pt) {
    const bool not_full = (count < K);
    const bool should_insert = not_full || (dist2 < max_dist2_);
    
    if (should_insert) {
      const uint8_t insert_idx = not_full ? count : worst_;
      
      dist2_[insert_idx] = dist2;
      points_[insert_idx] = pt;
      
      if (not_full) {
        count++;
        if (dist2 > max_dist2_) {
          max_dist2_ = dist2;
          worst_ = insert_idx;
        }
      } else if constexpr (K == 5) {
        update_worst_unrolled();
      } else {
        worst_ = std::max_element(dist2_, dist2_ + K) - dist2_;
        max_dist2_ = dist2_[worst_];
      }
    }
  }

private:
  inline void update_worst_unrolled() {
    float d0 = dist2_[0], d1 = dist2_[1], d2 = dist2_[2], d3 = dist2_[3], d4 = dist2_[4];
    
    uint8_t idx01 = d0 > d1 ? 0 : 1;
    float max01 = d0 > d1 ? d0 : d1;
    
    uint8_t idx23 = d2 > d3 ? 2 : 3;
    float max23 = d2 > d3 ? d2 : d3;
    
    uint8_t idx0123 = max01 > max23 ? idx01 : idx23;
    float max0123 = max01 > max23 ? max01 : max23;
    
    worst_ = max0123 > d4 ? idx0123 : 4;
    max_dist2_ = max0123 > d4 ? max0123 : d4;
  }

public:
  inline float max_dist2() const { return max_dist2_; }
};


template<typename Point>
class OctVox{
public:
  OctVox(const Point& pt, uint8_t local_idx)
  {
    if (local_idx >= counts_.size()) throw std::out_of_range("invalid subvoxel");
    counts_.fill(UNINIT_MASK);
    points_[local_idx] = pt;
    counts_[local_idx] = 1;
  }

  OctVox(const OctVox& other) : counts_(other.counts_) {
    for (std::size_t i = 0; i < counts_.size(); ++i)
      if (counts_[i]) points_[i] = other.points_[i];
  }

  void AddPoint(const Point& pt, uint8_t local_idx) {
    if (local_idx >= counts_.size()) throw std::out_of_range("invalid subvoxel");
    uint8_t& count = counts_[local_idx];
    Point& stored_point = points_[local_idx];
    if(count == UNINIT_MASK) {
      stored_point = pt;
      count = 1;
      return;
    }

    if(count >= MAX_POINTS_PER_SUBVOXEL) return;
    if ((pt - stored_point).squaredNorm() > DISTANCE_THRESHOLD_SQ) return;

    stored_point = (stored_point * count + pt) / (count + 1);
    ++count;
  }

  bool getPoint(const uint8_t local_idx, Point& pt) const {
    if (local_idx >= counts_.size() || counts_[local_idx] == UNINIT_MASK) return false;
    pt = points_[local_idx];
    return true;
  }

  static constexpr uint8_t UNINIT_MASK = 0x00;
  static constexpr uint8_t MAX_POINTS_PER_SUBVOXEL = 20;
  static constexpr double DISTANCE_THRESHOLD_SQ = 0.1 * 0.1;

  std::array<uint8_t, 8> counts_;
  std::array<Point, 8> points_;
};



template<typename Point, typename Scalar>
class OctVoxMap {
public:
  using Ptr = std::shared_ptr<OctVoxMap>;
  using KEY = Eigen::Vector3i;
  using Points = std::vector<Point, Eigen::aligned_allocator<Point>>;
  using KNNHeapType = KNNHeap<5, Point>;
  using OctVoxType = OctVox<Point>;

  struct Options {
    float resolution      = 0.5;   
    std::size_t capacity  = 1000000;

    Options(float __resolution, std::size_t __capacity) {
      resolution = __resolution;
      capacity = __capacity;
    }
  };

  

  OctVoxMap() = default;

  // The hash values are iterators into this map's LRU list.
  OctVoxMap(const OctVoxMap& other)
      : resolution_(other.resolution_), sub_inv_resolution_(other.sub_inv_resolution_),
        capacity_(other.capacity_), reset_map_(other.reset_map_),
        reset_map_count_(other.reset_map_count_), data_(other.data_),
        group_idx_max_(other.group_idx_max_) {
    grids_.reserve(data_.size());
    for (auto it = data_.begin(); it != data_.end(); ++it)
      grids_.insert(std::make_pair(it->first, it));
  }
  
  OctVoxMap(Options options){
    SetOptions(options);
    std::cout << " ---> OctVoxMap init. Resolution: " << resolution_ 
              << " Capacity: " << capacity_ << std::endl;
  }

  void SetOptions(const Options& options)
  {
    if (options.capacity == 0 || !(options.resolution > 0.f) ||
        !std::isfinite(options.resolution) || !std::isfinite(2.f / options.resolution))
      throw std::invalid_argument("invalid OctVoxMap resolution or capacity");
    if (!data_.empty() && options.resolution != resolution_)
      throw std::logic_error("clear OctVoxMap before changing resolution");
    resolution_ = options.resolution;
    capacity_ = options.capacity;
    sub_inv_resolution_ = 2.f / resolution_;
    trimToCapacity();
  }

  void insert(const Points& cloud_world);
  void printInfo() const;
  void getMap(std::vector<float>&) const;
  void saveMap(const std::string& filename = "map/OctVoxMap.pcd") const;
  void resetMap(const std::vector<float>&);
  void clear();

  // Concurrent reads require a stable map and a separate output per worker.
  void getTopK(const Point& point, KNNHeapType& top_K) const;

  bool fitAdaptivePlane(const Point& point_world, double min_spread_ratio,
                        std::array<double, 4>& abcd) const;

  void getTopK_VN(const Point& point, KNNHeapType& top_K) const;

  void reset_max_group(){
    group_idx_max_ = flat_search_order_offsets.size() - 1;
  }

  void decrease_max_group(){
    if(group_idx_max_ > 4) group_idx_max_--;
  }

  // size_t getMemoryUsageBytes() const {
  //   size_t bytes = 0;
  //   bytes += sizeof(*this);
  //   bytes += data_.size() * (sizeof(KEY) + sizeof(OctVoxType)
  //                           + sizeof(void*) * 2); // list node pointers
  //   bytes += grids_.size() * (sizeof(KEY) + sizeof(DATA_ITER)
  //                             + sizeof(size_t)); // hash & pair overhead
  //   bytes += grids_.bucket_count() * sizeof(void*); // bucket array
  //   return bytes;
  // }


private:
  bool fineKey(const Point& point, KEY& key) const {
    const Point scaled = point * sub_inv_resolution_;
    if (!scaled.allFinite() ||
        static_cast<double>(scaled.cwiseAbs().maxCoeff()) >= std::numeric_limits<int>::max())
      return false;
    key = scaled.array().floor().template cast<int>();
    return true;
  }

  void trimToCapacity() {
    while (data_.size() > capacity_) {
      grids_.erase(data_.back().first);
      data_.pop_back();
    }
  }

  float resolution_ = 0.5;
  float sub_inv_resolution_ = 4.0;
  std::size_t capacity_ = 1000000;

  bool reset_map_ = false;
  int reset_map_count_ = 0;

  const KEY nearby_grids_[19] = {
    KEY(0, 0, 0),
    KEY(-1, -1, 0), KEY(-1, 0, 0), KEY(-1, 1, 0), 
    KEY(0, -1, 0), KEY(0, 1, 0), 
    KEY(1, -1, 0), KEY(1, 0, 0), KEY(1, 1, 0), 
    KEY(0, 0, -1), KEY(1, 0, -1), KEY(-1, 0, -1), 
    KEY(0, 1, -1), KEY(0, -1, -1), 
    KEY(0, 0, 1), KEY(1, 0, 1), KEY(-1, 0, 1), 
    KEY(0, 1, 1), KEY(0, -1, 1)
  };

  /// HashShiftMix
  struct HASH_VEC {
    std::size_t operator()(const KEY &v) const {
      size_t h = static_cast<size_t>(v[0]);
      h ^= v[1] * 0x9e3779b9 + (h << 6) + (h >> 2);
      h ^= v[2] * 0x85ebca6b + (h << 6) + (h >> 2);
      return h;
    }
  };

  using DATA_LIST = std::list<std::pair<KEY, OctVoxType>>;
  using DATA_ITER = typename DATA_LIST::iterator;

  DATA_LIST data_;
  tsl::robin_map<KEY, DATA_ITER, HASH_VEC> grids_;

  int group_idx_max_ = flat_search_order_offsets.size() - 1;

};


template<typename Point, typename Scalar>
void OctVoxMap<Point, Scalar>::insert(const Points& cloud_world){
  if(reset_map_){
    reset_map_count_--;
    if(reset_map_count_ > 0){
      std::cout << "OctVoxMap::insert skip: reset_map_count_ = " << reset_map_count_ << std::endl;
      return;
    } 
    reset_map_ = false;
  }

  for(auto& pt : cloud_world){
    KEY fine_key;
    if (!fineKey(pt, fine_key)) continue;
    KEY key;
    key[0] = fine_key[0] >> 1;
    key[1] = fine_key[1] >> 1;
    key[2] = fine_key[2] >> 1;

    uint8_t dx = fine_key[0] & 1;
    uint8_t dy = fine_key[1] & 1;
    uint8_t dz = fine_key[2] & 1;
    uint8_t local_idx = (dz << 2) | (dy << 1) | dx;

    auto iter = grids_.find(key);
    if (iter == grids_.end()) {
      data_.emplace_front(std::piecewise_construct,
        std::forward_as_tuple(key),
        std::forward_as_tuple(pt, local_idx));
      grids_.insert(std::make_pair(key, data_.begin()));
      
      trimToCapacity();
    } else {
      iter->second->second.AddPoint(pt, local_idx);
      data_.splice(data_.begin(), data_, iter->second);
    }
  }
}


template<typename Point, typename Scalar>
void OctVoxMap<Point, Scalar>::getTopK(const Point& point, KNNHeapType& top_K) const {
  KEY fine_key;
  if (!fineKey(point, fine_key)) return;
  KEY key;
  key[0] = fine_key[0] >> 1;
  key[1] = fine_key[1] >> 1;
  key[2] = fine_key[2] >> 1;

  const int dx = fine_key[0] & 1;
  const int dy = fine_key[1] & 1;
  const int dz = fine_key[2] & 1;
  const int local_idx = (dz << 2) | (dy << 1) | dx;
  const KEY mirror_axis = KEY(1 - (dx << 1), 1 - (dy << 1), 1 - (dz << 1));
  
  const int pre_voxel_ptr_size = 8;
  const OctVoxType* top_voxels_2_search[pre_voxel_ptr_size];
  std::fill_n(top_voxels_2_search, pre_voxel_ptr_size, nullptr);
  
  for(uint8_t i = 0; i < pre_voxel_ptr_size; ++i)
  {
    KEY delta_key = mirror_axis.cwiseProduct(HKNN_neighbor_voxel[i]);
    KEY n_key = key + delta_key;
    if (auto iter = grids_.find(n_key); iter != grids_.end()) {
      top_voxels_2_search[i] = &iter->second->second;
    }
  }

  Point __sub_point;

  // The tabulated lower bounds are in metres for 0.5 m map voxels.
  const float scale = resolution_ / .5f;
  for (int group_idx = 0; group_idx < group_idx_max_; ++group_idx) {
    const uint8_t* group_it = flat_search_order.data() + flat_search_order_offsets[group_idx];
    const uint8_t* group_end = flat_search_order.data() + flat_search_order_offsets[group_idx + 1];

    while(group_it < group_end){
      const uint8_t neighbor_idx = *group_it++;
      uint8_t data_size = *group_it++;
      
      if(neighbor_idx < pre_voxel_ptr_size)
      {
        const OctVoxType* voxel_ptr = top_voxels_2_search[neighbor_idx];
        if (voxel_ptr) {
          while (data_size--) {
            uint8_t _local_idx = (*group_it++)^local_idx;
            if (voxel_ptr->getPoint(_local_idx, __sub_point)) {
              const float dist2 = (__sub_point - point).squaredNorm();
              top_K.try_insert(dist2, __sub_point);
            }
          }
        }
        else group_it+=data_size;
        continue;
      }

      KEY delta_key = mirror_axis.cwiseProduct(HKNN_neighbor_voxel[neighbor_idx]);
      const KEY n_key = key + delta_key;

      if (auto iter = grids_.find(n_key); iter != grids_.end()){
        const OctVoxType* voxel_ptr = &iter->second->second;
        while (data_size--){
          const uint8_t _local_idx = (*group_it++)^local_idx;
          if (voxel_ptr->getPoint(_local_idx, __sub_point)) {
            float dist2 = (__sub_point - point).squaredNorm();
            top_K.try_insert(dist2, __sub_point);
          }
        }
      }
      else group_it+=data_size;
    }

    if (top_K.count == 5 && top_K.max_dist2_ < orders_min_dis2[group_idx] * scale * scale)
      break;

  }
}


template<typename Point, typename Scalar>
bool OctVoxMap<Point, Scalar>::fitAdaptivePlane(const Point& point_world, double min_spread_ratio,
                                               std::array<double, 4>& abcd) const {
  if (!(min_spread_ratio >= 0. && min_spread_ratio <= 1.)) return false;
  KEY fine;
  if (!fineKey(point_world, fine)) return false;
  const KEY origin(fine.x() >> 1, fine.y() >> 1, fine.z() >> 1);
  const KEY parity(fine.x() & 1, fine.y() & 1, fine.z() & 1);
  const int local = parity.x() + 2 * parity.y() + 4 * parity.z();
  const KEY sign = KEY::Ones() - 2 * parity;

  // HKNN group 0 covers the nearest 3^3 subvoxels. Groups 1 and 2 extend
  // that cube to 5^3. Cache misses as well as hits for at most 27 lookups.
  static_assert(HKNN_neighbor_voxel.size() <= 64);
  std::array<const OctVoxType*, HKNN_neighbor_voxel.size()> cache;
  std::uint64_t visited = 0;
  const auto* next = flat_search_order.data();
  const Eigen::Vector3d query = point_world.template cast<double>();
  Eigen::Vector3d sum = Eigen::Vector3d::Zero();
  Eigen::Matrix3d second = Eigen::Matrix3d::Zero();
  int count = 0;
  for (const int last : {1, 3}) {
    const int previous = count;
    const auto* end = flat_search_order.data() + flat_search_order_offsets[last];
    while (next < end) {
      const auto index = *next++;
      const auto size = *next++;
      const auto bit = std::uint64_t{1} << index;
      if (!(visited & bit)) {
        const auto it = grids_.find(origin + sign.cwiseProduct(HKNN_neighbor_voxel[index]));
        cache[index] = it == grids_.end() ? nullptr : &it->second->second;
        visited |= bit;
      }
      const auto* voxel = cache[index];
      if (voxel) {
        for (int i = 0; i < size; ++i) {
          Point point;
          if (!voxel->getPoint(next[i] ^ local, point)) continue;
          // Query-relative moments retain precision far from the map origin.
          const Eigen::Vector3d delta = point.template cast<double>() - query;
          sum += delta;
          second.noalias() += delta * delta.transpose();
          ++count;
        }
      }
      next += size;
    }
    if (count < 4 || count == previous) continue;

    const Eigen::Vector3d mean = sum / count;
    const Eigen::Matrix3d covariance = second / count - mean * mean.transpose();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig;
    eig.computeDirect(covariance);
    if (eig.info() != Eigen::Success) continue;
    const auto& variance = eig.eigenvalues();
    const double thickness = std::max(0., variance[0]);
    // Limit both RMS thickness (10 cm) and its share of total variance.
    // A scan line also has low thickness, but no stable second axis.
    if (!variance.allFinite() || variance[2] <= 1e-12 ||
        thickness >= .01 || thickness >= .05 * variance.sum() ||
        variance[1] - thickness < min_spread_ratio * variance[2])
      continue;

    const Eigen::Vector3d normal = eig.eigenvectors().col(0);
    const Eigen::Vector3d lateral = mean - normal * normal.dot(mean);
    if (!normal.allFinite() || lateral.squaredNorm() > 9. * variance[2]) continue;
    abcd = {normal.x(), normal.y(), normal.z(), -normal.dot(query + mean)};
    return true;
  }
  return false;
}


template<typename Point, typename Scalar>
void OctVoxMap<Point, Scalar>::getTopK_VN(const Point& point, KNNHeapType& top_K) const{
  KEY fine;
  if (!fineKey(point, fine)) return;
  const KEY key(fine.x() >> 1, fine.y() >> 1, fine.z() >> 1);

  Point pt;
  for(const auto& delta : nearby_grids_) {
    const auto iter = grids_.find(key + delta);
    if (iter == grids_.end()) continue;
    const auto& voxel = iter->second->second;
    for(uint8_t _i = 0; _i < 8; ++_i) {
      if(!voxel.getPoint(_i, pt)) continue;
      float dist2 = (pt - point).squaredNorm();
      top_K.try_insert(dist2, pt);
    }
  }
}


template<typename Point, typename Scalar>
void OctVoxMap<Point, Scalar>::getMap(std::vector<float>& output) const{
  output.clear();
  output.reserve(data_.size() * 3);

  Point point;
  float pcl_point[3];
  for (const auto& voxel_pair : data_) {
    const OctVoxType& voxel = voxel_pair.second;
    for(uint8_t i = 0; i < 8; ++i) {
      if (!voxel.getPoint(i, point)) continue;
      pcl_point[0] = static_cast<float>(point.x());
      pcl_point[1] = static_cast<float>(point.y());
      pcl_point[2] = static_cast<float>(point.z());
      output.push_back(pcl_point[0]);
      output.push_back(pcl_point[1]);
      output.push_back(pcl_point[2]);
    }
  }
}


template<typename Point, typename Scalar>
void OctVoxMap<Point, Scalar>::resetMap(const std::vector<float>& input){
  if (input.size() % 3 != 0)
    throw std::invalid_argument("Expected XYZ triples when replacing OctVoxMap");
  clear();
  if (input.empty()) return;
  size_t num_points = input.size() / 3;

  Points cloud_world;
  cloud_world.reserve(num_points);

  for (size_t i = 0; i < num_points; ++i) {
    Point point(input[i * 3], input[i * 3 + 1], input[i * 3 + 2]);
    cloud_world.push_back(point);
  }

  insert(cloud_world);

  reset_map_ = true;
  reset_map_count_ = 10;
}


template<typename Point, typename Scalar>
void OctVoxMap<Point, Scalar>::saveMap(const std::string& filename) const {

  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZ>);
  size_t total_points = data_.size() * 8;
  
  cloud->points.reserve(total_points);
  
  for (const auto& voxel_pair : data_) {
    const OctVoxType& voxel = voxel_pair.second;
    for(uint8_t i = 0; i < 8; ++i) {
      pcl::PointXYZ pcl_point;
      Point point;
      if (!voxel.getPoint(i, point)) continue;
      pcl_point.x = static_cast<float>(point.x());
      pcl_point.y = static_cast<float>(point.y());
      pcl_point.z = static_cast<float>(point.z());
      cloud->points.push_back(pcl_point);
    }
  }
  
  cloud->width = cloud->points.size();
  cloud->height = 1;
  cloud->is_dense = true;
  
  savePcdAtomic(filename, *cloud);
}


template<typename Point, typename Scalar>
void OctVoxMap<Point, Scalar>::clear() {
  grids_.clear();
  data_.clear();
  reset_map_ = false;
  reset_map_count_ = 0;
}


template<typename Point, typename Scalar>
void OctVoxMap<Point, Scalar>::printInfo() const {
    std::cout << " ---> OctVoxMap info. Size: " << data_.size() 
              << " Capacity: " << capacity_ << std::endl;
}

}

#endif
