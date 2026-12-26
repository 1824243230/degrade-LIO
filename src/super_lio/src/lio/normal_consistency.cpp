#include "super_lio/lio/normal_consistency.h"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace LI2Sup {

void ScanNormals::extract(const BASIC::PointCloudType& cloud, double voxel_size,
                          double min_spread_ratio) {
  if (!(voxel_size > 0. && std::isfinite(voxel_size) && std::isfinite(1. / voxel_size)) ||
      !(min_spread_ratio >= 0. && min_spread_ratio <= 1.))
    throw std::invalid_argument("Invalid scan normal voxel size or spread ratio");
  slots_.clear();
  moments_.clear();
  planes_.clear();
  const double inverse = 1. / voxel_size;
  for (const auto& point : cloud) {
    const Eigen::Vector3d p = point.getVector3fMap().cast<double>();
    const Eigen::Array3d cell = (p.array() * inverse).floor();
    if (!(cell.abs() < std::numeric_limits<int>::max()).all()) continue;
    const Key key{int(cell.x()), int(cell.y()), int(cell.z())};
    const auto [it, inserted] = slots_.emplace(key, moments_.size());
    if (inserted) moments_.emplace_back();
    auto& m = moments_[it->second];
    m.sum += p;
    m.second.noalias() += p * p.transpose();
    ++m.count;
  }

  // Use insertion order, not hash traversal order, for repeatable reductions.
  for (const auto& m : moments_) {
    if (m.count < 6) continue;
    const Eigen::Vector3d center = m.sum / m.count;
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig;
    eig.computeDirect(m.second / m.count - center * center.transpose());
    if (eig.info() != Eigen::Success) continue;
    const auto& v = eig.eigenvalues();
    const double thickness = std::max(0., v[0]);
    // VINA-SLAM scan planarity and normal precision, with an additional
    // spread check to reject narrow strips on low-channel-count LiDAR.
    if (!v.allFinite() || v[1] <= 1.e-12 || thickness >= .0025 ||
        thickness > .12 * v[1] || v[1] - thickness < min_spread_ratio * v[2]) continue;
    const double fraction = thickness / (v.sum() + 1.e-10);
    planes_.push_back({center, eig.eigenvectors().col(0), (1. - fraction) / (.01 + fraction)});
  }
}

bool addNormalConstraint(const ScanPlane& scan, const Eigen::Vector3d& b, double weight,
                         Eigen::Matrix3d& information, Eigen::Vector3d& rhs) {
  const auto& n = scan.normal;
  const double w = weight * scan.precision;
  if (!(weight > 0. && w > 0. && std::isfinite(w)) ||
      !(std::abs(n.squaredNorm() - 1.) < 1.e-6 && std::abs(b.squaredNorm() - 1.) < 1.e-6))
    return false;
  const double dot = n.dot(b);
  if (std::abs(dot) < .7) return false;

  // VINA-SLAM VNC: r = (I - m m^T) R n, J = -(I - m m^T) R [n]x.
  // With b = R^T m, these are J^T J and -J^T r. Either normal may flip.
  const Eigen::Vector3d cross = n.cross(b);
  information.noalias() += w * (Eigen::Matrix3d::Identity() -
                                n * n.transpose() - cross * cross.transpose());
  rhs.noalias() += (w * dot) * cross;
  return true;
}

}  // namespace LI2Sup
