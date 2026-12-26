#pragma once

#include <cstddef>
#include <memory>

#include "super_lio/loop/types.h"

namespace super_loop {

struct GraphOptions {
  double odom_rotation_sigma = 0.002;     // radians per keyframe
  double odom_translation_sigma = 0.025;  // metres per keyframe
  double huber = 3.;                    // whitened residual norm
};

// Single worker owns the graph. Node IDs follow append order, starting at 0.
class PoseGraph {
 public:
  explicit PoseGraph(const GraphOptions& options = {});
  ~PoseGraph();

  void append(const Pose& odom);
  // BetweenFactor(history, current) measures X_history^-1 * X_current.
  // Information is expressed in the right tangent [rotation, translation].
  void closeLoop(std::size_t history, std::size_t current, const Pose& history_from_current,
                 const Matrix6& information);
  std::vector<Pose> estimate() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace super_loop
