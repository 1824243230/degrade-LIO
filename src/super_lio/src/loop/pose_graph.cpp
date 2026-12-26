#include "super_lio/loop/pose_graph.h"

#include <cmath>
#include <stdexcept>

#include <Eigen/Cholesky>
#include <gtsam/geometry/Pose3.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/slam/BetweenFactor.h>
#include <gtsam/slam/PriorFactor.h>

namespace super_loop {
namespace {

gtsam::Pose3 toPose3(const Pose& pose) {
  const auto R = pose.linear();
  if (!pose.matrix().allFinite() ||
      !pose.matrix().row(3).isApprox(Eigen::RowVector4d(0., 0., 0., 1.), 1e-9) ||
      !(R.transpose() * R).isIdentity(1e-3) || R.determinant() <= 0.)
    throw std::invalid_argument("Expected a finite rigid transform");
  // Remove small float roundoff from the LIO rotation before forming between factors.
  const Eigen::Quaterniond q(R);
  return gtsam::Pose3(gtsam::Rot3(q.normalized()), pose.translation());
}

gtsam::ISAM2Params parameters(const GraphOptions& options) {
  for (const double value : {options.odom_rotation_sigma, options.odom_translation_sigma,
                             options.huber})
    if (!std::isfinite(value) || value <= 0.)
      throw std::invalid_argument("Expected positive finite graph noise and Huber threshold");
  gtsam::ISAM2Params params;
  params.relinearizeSkip = 1;
  params.relinearizeThreshold = 1e-3;
  params.optimizationParams = gtsam::ISAM2GaussNewtonParams(1e-6);
  return params;
}

}  // namespace

struct PoseGraph::Impl {
  explicit Impl(const GraphOptions& options)
      : graph(parameters(options)), huber(options.huber) {
    gtsam::Vector6 sigmas;
    sigmas.head<3>().setConstant(options.odom_rotation_sigma);
    sigmas.tail<3>().setConstant(options.odom_translation_sigma);
    odom_noise = gtsam::noiseModel::Diagonal::Sigmas(sigmas);
  }

  gtsam::ISAM2 graph;
  gtsam::SharedNoiseModel odom_noise;
  double huber;
  std::size_t count = 0;
  gtsam::Pose3 last_odom;
};

PoseGraph::PoseGraph(const GraphOptions& options) : impl_(std::make_unique<Impl>(options)) {}
PoseGraph::~PoseGraph() = default;

void PoseGraph::append(const Pose& odom) {
  const auto current = toPose3(odom);
  const auto id = impl_->count;
  gtsam::NonlinearFactorGraph factors;
  gtsam::Values initial;
  if (id == 0) {
    const auto anchor = gtsam::noiseModel::Isotropic::Sigma(6, 1e-5);
    factors.add(gtsam::PriorFactor<gtsam::Pose3>(id, current, anchor));
    initial.insert(id, current);
  } else {
    // The measured step is always in the original odometry. Seed the next node
    // from its optimized parent so a previous loop correction is retained.
    const auto step = impl_->last_odom.between(current);
    factors.add(gtsam::BetweenFactor<gtsam::Pose3>(id - 1, id, step, impl_->odom_noise));
    const auto parent = impl_->graph.calculateEstimate<gtsam::Pose3>(id - 1);
    initial.insert(id, parent.compose(step));
  }
  impl_->graph.update(factors, initial);
  impl_->last_odom = current;
  ++impl_->count;
}

void PoseGraph::closeLoop(std::size_t history, std::size_t current,
                          const Pose& history_from_current, const Matrix6& information) {
  if (history >= current || current >= impl_->count)
    throw std::invalid_argument("Loop endpoints must satisfy history < current < graph size");
  const auto measured = toPose3(history_from_current);
  if (!information.allFinite() || !information.isApprox(information.transpose(), 1e-8))
    throw std::invalid_argument("Loop information must be finite and symmetric");
  const Eigen::LLT<Matrix6> llt(0.5 * information + 0.5 * information.transpose());
  if (llt.info() != Eigen::Success)
    throw std::invalid_argument("Loop information must be positive definite");
  // R^T R = information. Keep off-diagonal terms for oblique weak directions.
  const Matrix6 R = llt.matrixU();
  const auto noise = gtsam::noiseModel::Robust::Create(
      gtsam::noiseModel::mEstimator::Huber::Create(impl_->huber),
      gtsam::noiseModel::Gaussian::SqrtInformation(R, false));
  gtsam::NonlinearFactorGraph factors;
  factors.add(gtsam::BetweenFactor<gtsam::Pose3>(history, current, measured, noise));
  impl_->graph.update(factors, gtsam::Values());
  // Re-evaluate robust weights and relinearize nodes moved by closure.
  for (int pass = 0; pass < 3; ++pass) impl_->graph.update();
}

std::vector<Pose> PoseGraph::estimate() const {
  std::vector<Pose> result;
  result.reserve(impl_->count);
  const auto values = impl_->graph.calculateBestEstimate();
  for (std::size_t id = 0; id < impl_->count; ++id)
    result.emplace_back(values.at<gtsam::Pose3>(id).matrix());
  return result;
}

}  // namespace super_loop
