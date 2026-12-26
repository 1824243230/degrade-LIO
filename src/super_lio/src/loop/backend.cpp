#include "super_lio/loop/backend.h"

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <stdexcept>
#include <type_traits>
#include <unordered_set>
#include <yaml-cpp/yaml.h>

namespace super_loop {
namespace {
constexpr double kDegrees = 180. / 3.14159265358979323846;
double angle(const Pose& t) { return Eigen::AngleAxisd(t.linear()).angle() * kDegrees; }

// Use one real return per occupied cell. The order is independent of hash traversal.
class VoxelCloud {
 public:
  explicit VoxelCloud(double size) : size_(size) {
    if (!(size > 0. && std::isfinite(size))) throw std::invalid_argument("Invalid voxel size");
  }
  void add(const Eigen::Vector3f& p) {
    const Eigen::Array3d c = (p.cast<double>() / size_).array().floor();
    if (!c.isFinite().all() || c.abs().maxCoeff() > std::numeric_limits<int>::max())
      throw std::out_of_range("Invalid voxel coordinate");
    if (seen_.insert({int(c.x()),int(c.y()),int(c.z())}).second) points.push_back(p);
  }
  Cloud points;
 private:
  struct Hash {
    std::size_t operator()(const std::array<int,3>& c) const {
      return c[0] * 73856093u ^ c[1] * 19349663u ^ c[2] * 83492791u;
    }
  };
  double size_;
  std::unordered_set<std::array<int,3>,Hash> seen_;
};

Pose interpolateCorrection(const Pose& a, const Pose& b, double u) {
  Pose result = Pose::Identity();
  result.linear() = Eigen::Quaterniond(a.linear()).slerp(u, Eigen::Quaterniond(b.linear())).toRotationMatrix();
  result.translation() = (1.-u) * a.translation() + u * b.translation();
  return result;
}
}  // namespace

Options loadOptions(const std::string& file) {
  const auto cfg = YAML::LoadFile(file);
  if (!cfg.IsMap()) throw std::invalid_argument("Expected a loop parameter map");
  Options o;
  auto read = [](const YAML::Node& node, const char* key, auto& dest) {
    if (node && node[key]) dest = node[key].as<std::decay_t<decltype(dest)>>();
  };
  read(cfg,"keyframe_m",o.keyframe_m);
  read(cfg,"keyframe_deg",o.keyframe_deg);
  read(cfg,"keyframe_s",o.keyframe_s);
  read(cfg,"search_radius_m",o.search_radius_m);
  read(cfg,"max_pair_m",o.max_pair_m);
  read(cfg,"innovation_m",o.innovation_m);
  read(cfg,"innovation_deg",o.innovation_deg);
  read(cfg,"confirm_m",o.confirm_m);
  read(cfg,"confirm_deg",o.confirm_deg);
  read(cfg,"spacing_m",o.spacing_m);
  read(cfg,"submap_half_width",o.submap_half_width);
  read(cfg,"attempts_per_frame",o.attempts_per_frame);
  read(cfg,"confirmation_frames",o.confirmation_frames);
  const auto sc = cfg["scan_context"];
  read(sc,"top_k",o.scan.top_k);
  read(sc,"max_distance",o.scan.max_distance);
  read(sc,"max_radius",o.scan.max_radius);
  read(sc,"exclude_seconds",o.scan.exclude_seconds);
  const auto reg = cfg["registration"];
  read(reg,"kiss_voxel",o.registration.kiss_voxel);
  read(reg,"min_kiss_inliers",o.registration.min_kiss_inliers);
  read(reg,"voxel_size",o.registration.voxel_size);
  read(reg,"min_overlap",o.registration.min_overlap);
  read(reg,"max_rmse",o.registration.max_rmse);
  read(reg,"verification_radius",o.registration.verification_radius);
  read(reg,"weak_ratio",o.registration.weak_ratio);
  read(reg,"sigma_translation",o.registration.sigma_translation);
  read(reg,"sigma_rotation",o.registration.sigma_rotation);
  read(reg,"adaptive",o.registration.adaptive);
  const auto graph = cfg["graph"];
  read(graph,"odom_translation_sigma",o.graph.odom_translation_sigma);
  read(graph,"odom_rotation_sigma",o.graph.odom_rotation_sigma);
  read(graph,"huber",o.graph.huber);
  return o;
}

Backend::Backend(const Options& o) : options_(o), descriptors_(o.scan), graph_(o.graph) {
  for (const double v : {o.keyframe_m, o.keyframe_deg, o.keyframe_s, o.search_radius_m,
                         o.max_pair_m, o.innovation_m, o.innovation_deg, o.confirm_m,
                         o.confirm_deg, o.spacing_m, o.scan.exclude_seconds})
    if (!(v > 0. && std::isfinite(v))) throw std::invalid_argument("Invalid positive loop threshold");
  if (o.submap_half_width < 0 || o.submap_half_width > 20 || o.attempts_per_frame <= 0 ||
      o.confirmation_frames <= 2 * o.submap_half_width || !validRegistrationOptions(o.registration))
    throw std::invalid_argument("Invalid loop registration or confirmation settings");
}

bool Backend::process(const Frame& f) {
  if (finished_) throw std::logic_error("Already finished loop backend");
  if (!std::isfinite(f.stamp) || (!samples_.empty() && f.stamp <= samples_.back().stamp) ||
      !f.odom.matrix().allFinite() || !f.odom.linear().isUnitary(1.e-5) ||
      !f.odom.matrix().row(3).isApprox(Eigen::RowVector4d(0., 0., 0., 1.), 1.e-9) ||
      f.odom.linear().determinant() < 0.)
    throw std::invalid_argument("Invalid or out of order loop input");
  const Pose step = keys_.empty() ? Pose::Identity() : keys_.back().odom.inverse() * f.odom;
  const bool take = keys_.empty() || step.translation().norm() >= options_.keyframe_m ||
                    angle(step) >= options_.keyframe_deg || f.stamp - keys_.back().stamp >= options_.keyframe_s;
  if (take) {
    VoxelCloud scan(.6 * options_.registration.voxel_size);
    const double radius2 = options_.scan.max_radius * options_.scan.max_radius;
    for (const auto& p : f.cloud)
      if (p.allFinite() && p.squaredNorm() <= radius2) scan.add(p);
    graph_.append(f.odom);
    keys_.push_back({f.stamp,f.odom,std::move(scan.points)});
    optimized_.push_back(correction_ * f.odom);
    travel_.push_back((travel_.empty() ? 0. : travel_.back()) + step.translation().norm());
    // Delay verification until both submaps have the same temporal support.
    if (next_ + options_.submap_half_width < keys_.size()) detect(next_++);
  }
  samples_.push_back({f.stamp,f.odom,correction_ * f.odom});
  return take;
}

Cloud Backend::submap(std::size_t index) const {
  const std::size_t half = options_.submap_half_width;
  const auto begin = index - std::min(index, half);
  const auto end = std::min(keys_.size(), index + half + 1);
  VoxelCloud scan(options_.registration.voxel_size);
  for (std::size_t k = begin; k < end; ++k) {
    const auto relative = (keys_[index].odom.inverse() * keys_[k].odom).cast<float>();
    for (const auto& point : keys_[k].cloud) scan.add(relative * point);
  }
  return std::move(scan.points);
}

bool Backend::confirmed(const Attempt& a) const {
  // Transfer the previous measurement to this pair via two SHORT odometry
  // segments. Comparing raw transforms would reject a moving, reversing robot.
  for (auto it = attempts_.rbegin(); it != attempts_.rend(); ++it) {
    const auto& b = *it;
    if (b.reason == "accepted") break;
    if (a.current - b.current > std::size_t(options_.confirmation_frames)) break;
    // Both matches must be supported by distinct scans on each visit.
    const std::size_t width = 2 * options_.submap_half_width;
    const auto history_gap = std::max(a.history, b.history) - std::min(a.history, b.history);
    if (b.reason != "pending" || a.current - b.current <= width || history_gap <= width ||
        travel_[a.current] - travel_[b.current] < .5 * options_.keyframe_m ||
        std::abs(travel_[a.history] - travel_[b.history]) > 2. * options_.max_pair_m +
            travel_[a.current] - travel_[b.current]) continue;
    const Pose expected = keys_[a.history].odom.inverse() * keys_[b.history].odom *
        b.fit.target_from_source * keys_[b.current].odom.inverse() * keys_[a.current].odom;
    const Pose delta = expected.inverse() * a.fit.target_from_source;
    if (delta.translation().norm() <= options_.confirm_m && angle(delta) <= options_.confirm_deg) return true;
  }
  return false;
}

void Backend::detect(std::size_t i) {
  const auto& frame = keys_[i];
  const auto R = frame.odom.linear();
  const double yaw = std::atan2(R(1,0), R(0,0));
  const Eigen::Matrix3f tilt = (Eigen::AngleAxisd(-yaw,Eigen::Vector3d::UnitZ()) * R).cast<float>();
  Cloud leveled;
  leveled.reserve(frame.cloud.size());
  for (const auto& p : frame.cloud) leveled.push_back(tilt * p);
  // Apply both necessary bounds BEFORE top-K so impossible candidates do not
  // crowd out geometrically feasible ones in repeating corridors.
  const double search_radius = std::min(options_.search_radius_m,
                                        options_.max_pair_m + options_.innovation_m);
  auto matches = descriptors_.queryAndAdd(leveled, frame.stamp, [&](std::size_t j) {
    return i - j > 2u * options_.submap_half_width &&
           (optimized_[j].translation() - optimized_[i].translation()).norm() <= search_radius;
  });
  candidates_ += matches.size();
  if (matches.empty() || (last_loop_distance_ >= 0. &&
      travel_[i] - last_loop_distance_ < options_.spacing_m)) return;
  // Prefer a nearby candidate among similar descriptors. Opposite travel
  // directions are valid, so absolute heading is deliberately not penalized.
  const auto rank = [&](const ScanCandidate& m) {
    return m.distance + .1 * (optimized_[m.index].translation() -
           optimized_[i].translation()).norm() / options_.max_pair_m;
  };
  std::stable_sort(matches.begin(), matches.end(), [&](const auto& a, const auto& b) {
    return rank(a) < rank(b);
  });
  Cloud source;
  int tried = 0;
  for (const auto& m : matches) {
    const Pose prior = optimized_[m.index].inverse() * optimized_[i];
    if (tried++ >= options_.attempts_per_frame) break;
    const auto start = std::chrono::steady_clock::now();
    if (source.empty()) source = submap(i);
    const Eigen::Matrix3d expected = prior.linear();
    auto fit = registerLoop(submap(m.index), source, options_.registration, &expected,
                            std::max(45., 3. * options_.innovation_deg) / kDegrees);
    const auto elapsed = std::chrono::steady_clock::now() - start;
    Attempt a{m.index,i,m.distance,m.yaw,fit,fit.reason,
              std::chrono::duration<double,std::milli>(elapsed).count()};
    if (fit.accepted) {
      const Pose innovation = prior.inverse() * fit.target_from_source;
      if (angle(innovation) > options_.innovation_deg) a.reason = "rotation_gate";
      else if (fit.target_from_source.translation().norm() > options_.max_pair_m ||
               innovation.translation().norm() > options_.innovation_m) a.reason = "translation_gate";
      else if (!confirmed(a)) a.reason = "pending";
      else {
        graph_.closeLoop(m.index, i, fit.target_from_source, fit.information);
        refresh();
        ++loops_;
        last_loop_distance_ = travel_[i];
        a.reason = "accepted";
      }
    }
    attempts_.push_back(std::move(a));
    if (attempts_.back().reason == "accepted" || attempts_.back().reason == "pending") break;
  }
}

void Backend::refresh() {
  optimized_ = graph_.estimate();
  if (!keys_.empty()) correction_ = optimized_.back() * keys_.back().odom.inverse();
}

void Backend::finish() {
  if (finished_) return;
  while (next_ < keys_.size()) detect(next_++);
  if (!keys_.empty()) refresh();
  finished_ = true;
}

Cloud Backend::globalMap(double resolution) const {
  VoxelCloud map(resolution);
  for (std::size_t k = 0; k < keys_.size(); ++k) {
    const auto transform = optimized_[k].cast<float>();
    for (const auto& p : keys_[k].cloud) map.add(transform * p);
  }
  return std::move(map.points);
}

std::vector<Pose> Backend::trajectory() const {
  // Interpolate the global correction, retaining all non-keyframe LIO motion.
  std::vector<Pose> corrections, output;
  for (std::size_t k = 0; k < keys_.size(); ++k)
    corrections.push_back(optimized_[k] * keys_[k].odom.inverse());
  std::size_t k = 0;
  for (const auto& sample : samples_) {
    while (k + 1 < keys_.size() && sample.stamp >= keys_[k+1].stamp) ++k;
    Pose delta = corrections[k];
    if (k + 1 < keys_.size()) {
      const double u = (sample.stamp - keys_[k].stamp) / (keys_[k+1].stamp - keys_[k].stamp);
      delta = interpolateCorrection(delta, corrections[k+1], u);
    }
    output.push_back(delta * sample.odom);
  }
  return output;
}

}  // namespace super_loop
