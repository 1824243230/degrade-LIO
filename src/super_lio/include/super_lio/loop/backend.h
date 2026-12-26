#pragma once

#include "super_lio/loop/frame_io.h"
#include "super_lio/loop/pose_graph.h"
#include "super_lio/loop/registration.h"
#include "super_lio/loop/scan_context.h"

namespace super_loop {

struct Options {
  ScanOptions scan;
  RegistrationOptions registration;
  GraphOptions graph;
  double keyframe_m = 1.0;
  double keyframe_deg = 20.;
  double keyframe_s = 4.;
  double search_radius_m = 8.;
  double max_pair_m = 3.;
  double innovation_m = 2.;
  double innovation_deg = 15.;
  double confirm_m = .45;
  double confirm_deg = 5.;
  double spacing_m = 5.;
  int submap_half_width = 1;
  int attempts_per_frame = 2;
  int confirmation_frames = 7;
};

Options loadOptions(const std::string& file);

struct Attempt {
  std::size_t history, current;
  double descriptor_distance, yaw;
  RegistrationResult fit;
  std::string reason;
  double elapsed_ms;
};

struct Sample {
  double stamp;
  Pose odom, live;
};

// Single writer. The ROS node and offline replay share this exact implementation.
class Backend {
 public:
  explicit Backend(const Options& options);
  bool process(const Frame& frame);
  void finish();
  const Pose& mapFromOdom() const { return correction_; }
  const std::vector<Frame>& keyframes() const { return keys_; }
  const std::vector<Pose>& optimized() const { return optimized_; }
  const std::vector<Attempt>& attempts() const { return attempts_; }
  const std::vector<Sample>& samples() const { return samples_; }
  std::size_t loopCount() const { return loops_; }
  std::size_t candidateCount() const { return candidates_; }
  Cloud globalMap(double resolution) const;
  void save(const std::string& new_directory) const;
  std::vector<Pose> trajectory() const;

 private:
  Cloud submap(std::size_t index) const;
  void detect(std::size_t index);
  bool confirmed(const Attempt& current) const;
  void refresh();
  Options options_;
  ScanContext descriptors_;
  PoseGraph graph_;
  std::vector<Frame> keys_;
  std::vector<Pose> optimized_;
  std::vector<double> travel_;
  std::vector<Sample> samples_;
  std::vector<Attempt> attempts_;
  Pose correction_ = Pose::Identity();
  std::size_t next_ = 0, loops_ = 0, candidates_ = 0;
  double last_loop_distance_ = -1.;
  bool finished_ = false;
};

}  // namespace super_loop
