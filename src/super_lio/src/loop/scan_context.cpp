#include "super_lio/loop/scan_context.h"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace super_loop {
namespace {
constexpr double kTwoPi = 6.2831853071795864769;
constexpr int kMinOccupiedSectors = 3;
}  // namespace

ScanContext::ScanContext(const ScanOptions& options) : options_(options) {
  if (options_.top_k <= 0 || options_.top_k > 10000 || !std::isfinite(options_.max_radius) ||
      !(options_.max_radius > 0.) || !std::isfinite(options_.exclude_seconds) ||
      options_.exclude_seconds < 0. ||
      !(options_.max_distance >= 0. && options_.max_distance <= 1.)) {
    throw std::invalid_argument("Invalid Scan Context retrieval settings");
  }
}

ScanContext::Descriptor ScanContext::describe(const Cloud& cloud, double stamp) const {
  Descriptor result;
  result.stamp = stamp;
  result.grid.setZero(kRings, kSectors);
  for (const auto& p : cloud) {
    if (!p.allFinite() || std::abs(p.z()) > options_.max_radius) continue;
    const double x = p.x(), y = p.y();
    const double radius = std::sqrt(x * x + y * y);
    if (radius <= 0. || radius > options_.max_radius) continue;
    const int ring = std::min(kRings - 1, int((radius / options_.max_radius) * kRings));
    // Centre sector 0 on +X to avoid a cut across this axis.
    int sector = int(std::round(std::atan2(y, x) * kSectors / kTwoPi));
    if (sector < 0) sector += kSectors;
    float& cell = result.grid(ring, sector);
    cell = std::max(cell, p.z() + 2.f);
  }
  result.ring_key = result.grid.rowwise().mean();
  for (int i = 0; i < kSectors; ++i) {
    auto column = result.grid.col(i);
    const float norm = column.norm();
    if (norm > 0.f) {
      column /= norm;
      ++result.occupied;
    }
  }
  return result;
}

ScanCandidate ScanContext::compare(const Descriptor& query, const Descriptor& target,
                                   std::size_t index) {
  // A positive rotation sends query sector i to target sector i + shift.
  // Check the full circle so that opposite-direction revisits remain eligible.
  float best = -1.f;
  int best_shift = 0;
  for (int shift = 0; shift < kSectors; ++shift) {
    const int split = kSectors - shift;
    const float sum =
        query.grid.leftCols(split).cwiseProduct(target.grid.rightCols(split)).sum() +
        query.grid.rightCols(shift).cwiseProduct(target.grid.leftCols(shift)).sum();
    if (sum > best) {
      best = sum;
      best_shift = shift;
    }
  }
  // Penalize missing angular support: a single common sector should not
  // produce a perfect average cosine when the other columns are disjoint.
  const double similarity = double(best) / std::max(query.occupied, target.occupied);
  if (best_shift >= kSectors / 2) best_shift -= kSectors;
  return {index, std::max(0., 1. - similarity), best_shift * kTwoPi / kSectors};
}

std::vector<ScanCandidate> ScanContext::queryAndAdd(
    const Cloud& gravity_aligned, double stamp,
    const std::function<bool(std::size_t)>& eligible) {
  if (!std::isfinite(stamp) || (!history_.empty() && stamp < history_.back().stamp))
    throw std::invalid_argument("Scan Context requires ordered finite timestamps");

  Descriptor query = describe(gravity_aligned, stamp);
  std::vector<ScanCandidate> matches;
  if (query.occupied >= kMinOccupiedSectors) {
    // Exact nearest ring keys. Only the shortlist needs a circular search.
    std::vector<std::pair<float, std::size_t>> keys;
    keys.reserve(history_.size());
    for (std::size_t i = 0; i < history_.size(); ++i) {
      const Descriptor& entry = history_[i];
      if (stamp - entry.stamp < options_.exclude_seconds) break;
      if (entry.occupied < kMinOccupiedSectors || (eligible && !eligible(i))) continue;
      keys.emplace_back((query.ring_key - entry.ring_key).squaredNorm(), i);
    }
    const std::size_t top_k = static_cast<std::size_t>(options_.top_k);
    const std::size_t limit = std::max<std::size_t>(30, 4 * top_k);
    if (keys.size() > limit) {
      std::nth_element(keys.begin(), keys.begin() + limit, keys.end());
      keys.resize(limit);
    }

    for (const auto& key : keys) {
      const auto candidate = compare(query, history_[key.second], key.second);
      if (candidate.distance <= options_.max_distance) matches.push_back(candidate);
    }
    std::sort(matches.begin(), matches.end(), [](const ScanCandidate& a, const ScanCandidate& b) {
      if (a.distance == b.distance) return a.index < b.index;
      return a.distance < b.distance;
    });
    if (matches.size() > top_k) matches.resize(top_k);
  }
  history_.push_back(std::move(query));
  return matches;
}
}  // namespace super_loop
