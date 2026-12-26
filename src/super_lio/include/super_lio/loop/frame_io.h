#pragma once

#include "super_lio/loop/types.h"
#include <cstdint>
#include <fstream>
#include <stdexcept>
#include <string>

namespace super_loop {

// Local replay cache. Each record mirrors /lio/body/cloud_pose and contains
// no reference poses. Store components explicitly, never Eigen object padding.
struct Frame {
  double stamp;
  Pose odom;
  Cloud cloud;
};

inline void writeFrame(std::ostream& out, const Frame& f) {
  if (f.cloud.empty() || f.cloud.size() > 2000000)
    throw std::runtime_error("Invalid LIO scan size");
  const auto& p = f.odom.translation();
  const Eigen::Quaterniond q(f.odom.linear());
  const double data[] = {f.stamp,p.x(),p.y(),p.z(),q.x(),q.y(),q.z(),q.w()};
  const std::uint32_t n = f.cloud.size();
  out.write(reinterpret_cast<const char*>(data), sizeof(data));
  out.write(reinterpret_cast<const char*>(&n), sizeof(n));
  static_assert(sizeof(Eigen::Vector3f) == 3 * sizeof(float));
  out.write(reinterpret_cast<const char*>(f.cloud.data()), n * sizeof(Eigen::Vector3f));
}

inline bool readFrame(std::istream& in, Frame& f) {
  if (in.peek() == std::char_traits<char>::eof()) return false;
  double data[8];
  std::uint32_t n;
  if (!in.read(reinterpret_cast<char*>(data), sizeof(data)) ||
      !in.read(reinterpret_cast<char*>(&n), sizeof(n)) || n > 2000000 || !n)
    throw std::runtime_error("Invalid or truncated LIO frame header");
  f.stamp = data[0];
  f.odom = Pose::Identity();
  f.odom.translation() = Eigen::Map<Eigen::Vector3d>(data+1);
  const Eigen::Quaterniond q = Eigen::Map<Eigen::Quaterniond>(data+4);
  if (!q.coeffs().allFinite() || std::abs(q.norm()-1.) > .01)
    throw std::runtime_error("Invalid LIO frame orientation");
  f.odom.linear() = q.normalized().toRotationMatrix();
  f.cloud.resize(n);
  if (!in.read(reinterpret_cast<char*>(f.cloud.data()), n * sizeof(Eigen::Vector3f)))
    throw std::runtime_error("Truncated LIO scan");
  return true;
}

}  // namespace super_loop
