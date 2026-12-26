#include "super_lio/loop/backend.h"

#include <filesystem>
#include <iomanip>

namespace super_loop {
namespace {
std::ofstream output(const std::filesystem::path& dir, const char* name) {
  std::ofstream out(dir / name);
  out.exceptions(std::ios::failbit | std::ios::badbit);
  out << std::fixed << std::setprecision(9);
  return out;
}

void pose(std::ostream& out, const Pose& p, char sep) {
  const auto t = p.translation();
  const Eigen::Quaterniond q(p.linear());
  out << t.x() << sep << t.y() << sep << t.z() << sep << q.x() << sep << q.y() << sep
      << q.z() << sep << q.w() << '\n';
}
}  // namespace

void Backend::save(const std::string& dir) const {
  if (!finished_ || keys_.empty()) throw std::logic_error("No finalized loop trajectory");
  if (!std::filesystem::create_directories(dir))
    throw std::runtime_error("Choose a new loop output directory: " + dir);
  auto baseline = output(dir, "lio.tum");
  auto live = output(dir, "online.tum");
  auto final = output(dir, "optimized.tum");
  auto key = output(dir, "keyframes.tum");
  auto log = output(dir, "attempts.csv");
  const auto paths = trajectory();
  for (std::size_t k = 0; k < samples_.size(); ++k) {
    const auto& s = samples_[k];
    pose(baseline << s.stamp << ' ', s.odom, ' ');
    pose(live << s.stamp << ' ', s.live, ' ');
    pose(final << s.stamp << ' ', paths[k], ' ');
  }
  for (std::size_t k = 0; k < keys_.size(); ++k)
    pose(key << keys_[k].stamp << ' ', optimized_[k], ' ');
  log << "history,current,history_stamp,current_stamp,sc_distance,sc_yaw,reason,kiss_inliers,"
         "inliers,overlap,rmse,weak,match_ms,tx,ty,tz,qx,qy,qz,qw\n";
  for (const auto& a : attempts_) {
    const auto& r = a.fit;
    log << a.history << ',' << a.current << ',' << keys_[a.history].stamp << ','
        << keys_[a.current].stamp << ',' << a.descriptor_distance << ',' << a.yaw << ','
        << a.reason << ',' << r.coarse_inliers << ',' << r.inliers << ',' << r.overlap
        << ',' << r.rmse << ',' << r.weak_directions << ',' << a.elapsed_ms << ',';
    pose(log, r.target_from_source, ',');
  }
  for (auto* out : {&baseline, &live, &final, &key, &log}) out->close();
}
}  // namespace super_loop
