#include "super_lio/lio/corridor_geometry.h"

#include <Eigen/Eigenvalues>
#include <algorithm>
#include <cmath>
#include <limits>

namespace LI2Sup {
namespace {
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using Matrix = CorridorGeometry::Matrix;

// Equal weight per surface patch, irrespective of the number of beams.
struct Evidence {
  Matrix information = Matrix::Zero();
  double normal_spread = 0.;
  std::size_t count = 0;

  void accumulate(const Matrix& patch, double spread) {
    information += patch;
    normal_spread += spread;
    ++count;
  }
};

struct Directions {
  Mat observed_rotation = Mat::Identity();
  Mat compensation = Mat::Zero();
  Mat axes = Mat::Identity();
  Vec values = Vec::Zero();
  int rotations = 0;
  int translations = 0;
  double noise = 0.;

  bool estimate(const Evidence& evidence) {
    if (evidence.count < 6 || !evidence.information.allFinite()) return false;
    const Matrix h = evidence.information / double(evidence.count);
    const Eigen::SelfAdjointEigenSolver<Mat> angular(h.topLeftCorner<3, 3>());
    if (angular.info() != Eigen::Success) return false;
    const double cutoff = std::max(1e-12, angular.eigenvalues().maxCoeff() * 1e-9);
    Vec reciprocals = Vec::Zero();
    for (int i = 0; i < 3; ++i) {
      if (angular.eigenvalues()[i] > cutoff) {
        reciprocals[i] = 1. / angular.eigenvalues()[i];
      } else {
        const auto axis = angular.eigenvectors().col(i);
        observed_rotation.noalias() -= axis * axis.transpose();
        ++rotations;
      }
    }
    // Schur complement measures the translation information left after
    // allowing the best compensating rotation for each translation.
    const Mat cross = h.topRightCorner<3, 3>();
    compensation = -angular.eigenvectors() * reciprocals.asDiagonal()
                   * angular.eigenvectors().transpose() * cross;
    const Mat schur = h.bottomRightCorner<3, 3>() + cross.transpose() * compensation;
    const Eigen::SelfAdjointEigenSolver<Mat> spatial((schur + schur.transpose()) * .5);
    if (spatial.info() != Eigen::Success || !spatial.eigenvalues().allFinite() ||
        spatial.eigenvalues().minCoeff() < -1e-8) return false;
    axes = spatial.eigenvectors();
    values = spatial.eigenvalues().cwiseMax(0.);
    constexpr double half_degree = 0.00872664626;
    noise = 2. * std::max(half_degree * half_degree,
                          evidence.normal_spread / double(evidence.count));
    for (int i = 0; i < 3; ++i) {
      const bool gap = i < 2 && values[i + 1] > noise &&
                       values[i] <= std::min(.02, .08 * values[i + 1]);
      if (values[i] <= noise || gap) translations = i + 1;
    }
    return true;
  }
};
}  // namespace

void CorridorGeometry::begin(double rotation_length) {
  length_ = rotation_length;
  samples_.clear();
  result_ = {};
  pending_ = false;
}

void CorridorGeometry::add(const Vec& point_body, const Vec& normal_body, const Vector& jacobian) {
  if (!(length_ > 0.) || !std::isfinite(length_) || !jacobian.allFinite() ||
      !(std::abs(normal_body.squaredNorm() - 1.) < 1e-3)) return;
  const Vec cell = (point_body * (4. / length_)).array().floor();
  if (!cell.allFinite() || cell.cwiseAbs().maxCoeff() > std::numeric_limits<int>::max()) return;
  Eigen::Index face;
  normal_body.cwiseAbs().maxCoeff(&face);
  // A plane is unchanged if the fitter picks the opposite normal sign.
  const Vec normal = normal_body.normalized() * (normal_body[face] >= 0. ? 1. : -1.);
  samples_.push_back({{int(cell.x()), int(cell.y()), int(cell.z()), int(face)}, normal, jacobian});
  samples_.back().row.head<3>() /= length_;
}

const CorridorGeometry::Result& CorridorGeometry::analyze() {
  pending_ = true;
  result_ = {};
  std::sort(samples_.begin(), samples_.end(),
            [](const Sample& a, const Sample& b) { return a.key < b.key; });
  Evidence all, subset[2];
  for (std::size_t i = 0; i < samples_.size();) {
    const auto& key = samples_[i].key;
    const auto start = i;
    Vec normal = Vec::Zero();
    Matrix patch = Matrix::Zero();
    do {
      const auto& sample = samples_[i++];
      normal += sample.normal;
      patch.noalias() += sample.row * sample.row.transpose();
    } while (i < samples_.size() && samples_[i].key == key);
    patch /= double(i - start);
    const double spread = std::max(0., 1. - normal.norm() / double(i - start));
    all.accumulate(patch, spread);
    subset[(key[0] ^ key[1] ^ key[2]) & 1].accumulate(patch, spread);
  }
  result_.patches = all.count;
  Directions fit;
  if (!fit.estimate(all)) return result_;
  if (fit.translations == 1) {
    // Reject mutually inconsistent corridor axes from disjoint spatial cells.
    Directions even, odd;
    constexpr double cos_fifteen_degrees = .965925826;
    if (even.estimate(subset[0]) && odd.estimate(subset[1]) &&
        even.translations == 1 && odd.translations == 1 &&
        std::abs(even.axes.col(0).dot(odd.axes.col(0))) < cos_fifteen_degrees) return result_;
  }

  next_recovered_frames_ = 0;
  weak_axes_ = fit.axes;
  if (previous_dimension_ && !fit.translations) {
    const int last = previous_dimension_ - 1;
    if (fit.values[last] > fit.noise &&
        (last == 2 || fit.values[last] > .03 || fit.values[last] >= .15 * fit.values[last + 1]))
      next_recovered_frames_ = recovered_frames_ + 1;
    if (next_recovered_frames_ < 3) {
      weak_axes_ = previous_axes_;
      fit.translations = previous_dimension_;
    }
  }

  // Orthogonal projection in [length * rotation, translation]. Recompute
  // rotational coupling in the current body frame even for a held world axis.
  projection_.setIdentity();
  projection_.topLeftCorner<3, 3>() = fit.observed_rotation;
  for (int i = 0; i < fit.translations; ++i) {
    Vector direction;
    direction << fit.compensation * weak_axes_.col(i), weak_axes_.col(i);
    const Vector remaining = projection_ * direction;
    const double norm2 = remaining.squaredNorm();
    if (!(norm2 > 1e-12)) return result_;
    projection_.noalias() -= remaining * remaining.transpose() / norm2;
  }
  projection_.topRightCorner<3, 3>() /= length_;
  projection_.bottomLeftCorner<3, 3>() *= length_;
  result_.valid = projection_.allFinite();
  result_.spectrum = fit.values;
  result_.weak_rotation = fit.rotations;
  result_.weak_translation = fit.translations;
  if (fit.translations == 1) result_.axis = weak_axes_.col(0);
  return result_;
}

bool CorridorGeometry::project(Matrix& information, Vector& rhs, const Vector& delta) const {
  if (!result_.valid || (!result_.weak_translation && !result_.weak_rotation)) return false;
  // For H dx = -r, projecting the total perturbation from the prediction
  // changes both H to H B and r to r - H(I-B)delta.
  const Vector offset = delta - projection_ * delta;
  const Vector b = projection_.transpose() * (rhs + information * offset);
  const Matrix h = projection_.transpose() * information * projection_;
  if (!b.allFinite() || !h.allFinite()) return false;
  rhs = b;
  information = .5 * h + .5 * h.transpose();
  return true;
}

void CorridorGeometry::commit() {
  if (!pending_) return;
  pending_ = false;
  recovered_frames_ = 0;
  if (!result_.valid) return;
  previous_dimension_ = result_.weak_translation;
  previous_axes_ = weak_axes_;
  if (previous_dimension_) recovered_frames_ = next_recovered_frames_;
}

void CorridorGeometry::reset() {
  previous_dimension_ = recovered_frames_ = 0;
  begin();
}

}  // namespace LI2Sup
