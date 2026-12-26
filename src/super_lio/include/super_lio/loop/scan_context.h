#pragma once

#include "super_lio/loop/types.h"

#include <cstddef>
#include <functional>
#include <vector>

namespace super_loop {

struct ScanCandidate {
  std::size_t index;  // Zero-based keyframe index, including non-retrievable frames.
  double distance;
  double yaw;        // Rotation from the current leveled frame to the historical one, radians.
};

struct ScanOptions {
  int top_k = 5;
  double max_distance = 0.35;
  double exclude_seconds = 30.;
  double max_radius = 30.;  // metres
};

// Scan Context (Kim & Kim, IROS 2018). Gravity-aligned points must retain
// their local heading. Matches are sorted by distance, then keyframe index.
class ScanContext {
 public:
  explicit ScanContext(const ScanOptions& options = {});

  // Query before inserting, even when the time exclusion is zero. A sparse
  // or empty cloud still consumes its keyframe index. An optional predicate
  // filters historical indices before shortlisting nearest ring keys.
  std::vector<ScanCandidate> queryAndAdd(
      const Cloud& gravity_aligned, double stamp,
      const std::function<bool(std::size_t)>& eligible = {});

 private:
  static constexpr int kRings = 20;
  static constexpr int kSectors = 60;
  struct Descriptor {
    double stamp;
    Eigen::Matrix<float, kRings, 1> ring_key;
    // Column-major, contiguous sectors. Dynamic storage keeps ring keys
    // together in memory during candidate search and avoids copying grids.
    Eigen::Matrix<float, kRings, Eigen::Dynamic> grid;
    int occupied = 0;
  };

  Descriptor describe(const Cloud& cloud, double stamp) const;
  static ScanCandidate compare(const Descriptor& query, const Descriptor& target,
                               std::size_t index);

  ScanOptions options_;
  std::vector<Descriptor> history_;
};

}  // namespace super_loop
