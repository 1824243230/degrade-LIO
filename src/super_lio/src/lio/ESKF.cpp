#include "super_lio/lio/ESKF.h"

using namespace BASIC;

namespace LI2Sup{


/// [1] SEfB: P195：（7.37a） P203: (7.76a) (7.77a)  P220: Table 7-2 
/// [2] VSLAM14: P71: (4.26)  P73: (4.32)
/// [3] Proportional Derivative (PD) Control on the Euclidean Group.  A_matrix
/// [1] = [2] <===> [3]

static inline M3d RightJacobianSO3(const V3& ang_vel, const scalar& dt) {
  const V3d w = ang_vel.template cast<double>();
  const double dt_d = static_cast<double>(dt);
  M3d Jr = M3d::Identity();
  if (!w.allFinite() || !std::isfinite(dt_d)) {
    return Jr;
  }
  const V3d phi = w * dt_d;
  const double theta = phi.norm();
  if (!std::isfinite(theta)) {
    return Jr;
  }
  M3d K;
  K << 0.0,     -phi.z(),  phi.y(),
       phi.z(),  0.0,     -phi.x(),
      -phi.y(),  phi.x(),  0.0;

  const M3d K2 = K * K;
  double A, B;
  // J_r(phi) = I - A * phi^ + B * phi^2
  // A = (1 - cos(theta)) / theta^2
  // B = (theta - sin(theta)) / theta^3
  if (theta < 1e-6) {  // Taylor expansion to avoid small angle numerical reduction
    const double theta2 = theta * theta;
    const double theta4 = theta2 * theta2;
    A = 0.5 - theta2 / 24.0 + theta4 / 720.0;
    B = 1.0 / 6.0 - theta2 / 120.0 + theta4 / 5040.0;
  } else {
    const double theta2 = theta * theta;
    const double theta3 = theta2 * theta;
    A = (1.0 - std::cos(theta)) / theta2;
    B = (theta - std::sin(theta)) / theta3;
  }
  Jr = M3d::Identity() - A * K + B * K2;
  return Jr;
}


/// left jacobian
M3d A_matrix(const V3 & v){
  M3d res;
  double squaredNorm = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
	double norm = std::sqrt(squaredNorm);
	if(norm < 1e-6){
		res = M3d::Identity();
	}
	else{
    M3d K;
    K << 0.0, -v[2], v[1], v[2], 0.0, -v[0], -v[1], v[0], 0.0;
		res = M3d::Identity() + (1 - std::cos(norm)) / squaredNorm * K 
        + (1 - std::sin(norm) / norm) / squaredNorm * K * K;
	}
  return res;
}


void ESKF::SetInitialConditions(Options options, const V3& init_bg, 
                                const V3& init_ba, const float imu_scale,
                                const V3& gravity) 
{
  BuildNoise(options);
  options_ = options;
  bg_ = init_bg;
  ba_ = init_ba;
  g_ = gravity;
  gravity_norm_ = gravity.norm();
  imu_scale_ = imu_scale;

  P_ = 1e-4 * M18::Identity();
  P_.template block<3, 3>(0, 0) = 0.1 * M_PI / 180.0 * M3::Identity();   // r

}


void ESKF::SetX(const SysState& x) {
  // A pose timestamp alone does not supply a left-hand IMU measurement.
  current_time_ = last_obs_time_ = x.timestamp;
  last_imu_time_ = forward_time_ = current_obs_time_ = -1.;
  global_acc_.setZero();
  body_omega_.setZero();
  R_ = x.R;
  p_ = x.p;
  v_ = x.v;
  bg_ = x.bg;
  ba_ = x.ba;
  fw_R_ = R_;
  fw_p_ = p_;
  fw_v_ = v_;
}


void ESKF::BuildNoise(const Options& options) {
  double et = options.gyro_var_;
  double ev = options.acce_var_;
  double eg = options.bias_gyro_var_;
  double ea = options.bias_acce_var_;

  double et2 = et;  // * et;
  double ev2 = ev;  // * ev;
  double eg2 = eg;  // * eg;
  double ea2 = ea;  // * ea;

  // set Q
  Q_.diagonal() << et2, et2, et2,    // ng: r
                   ev2, ev2, ev2,    // na: v  -> p
                   eg2, eg2, eg2,    // nbg: bg -> w -> r
                   ea2, ea2, ea2;    // nba: ba -> a -> v -> p
}

void ESKF::Update() {
  R_ = R_ * SO3::Exp(dx_.template block<3, 1>(0, 0));
  p_ += dx_.template block<3, 1>(3, 0);
  v_ += dx_.template block<3, 1>(6, 0);

  bg_ += dx_.template block<3, 1>(9, 0);
  ba_ += dx_.template block<3, 1>(12, 0);

  g_ += dx_.template block<3, 1>(15, 0);
  g_ = gravity_norm_ * g_.normalized();
}

void ESKF::resetForward() {
  fw_R_ = R_;
  fw_p_ = p_;
  fw_v_ = v_;
  forward_time_ = last_imu_time_;
  forward_last_imu_ = last_imu_;
}

static bool validReading(const IMUData& imu) {
  return std::isfinite(imu.secs) && imu.acc.allFinite() && imu.gyr.allFinite();
}

bool ESKF::Predict(const IMUData& imu, DynamicState& state_imu, DynamicState& state_robot){
  if(!init_ || !validReading(imu)) {
    return false;
  }

  /// first time predict
  if(forward_time_ < 0){
    forward_time_ = imu.secs;
    forward_last_imu_ = imu;
    return false;
  }

  double dt = imu.secs - forward_time_;

  if(dt <= 0 || dt > kMaxImuInterval){
    return false;
  }

  V3 acc = 0.5 * (imu.acc + forward_last_imu_.acc);
  acc = imu_scale_ * acc;
  acc = acc - ba_;
  
  V3 gyr = 0.5 * (imu.gyr + forward_last_imu_.gyr) - bg_;
  V3 new_p = fw_p_ + fw_v_ * dt + 0.5 * (fw_R_.R() * acc) * dt * dt + 0.5 * g_ * dt * dt;
  V3 new_v = fw_v_ + fw_R_.R() * acc * dt + g_ * dt;
  const SO3 new_R = fw_R_ * SO3(SO3::Exp_m3(gyr, dt));

  fw_R_ = new_R;
  fw_v_ = new_v;
  fw_p_ = new_p;

  state_imu.time = imu.secs;
  state_imu.R = fw_R_.R_;
  state_imu.p = fw_p_;
  state_imu.v = fw_v_;
  state_imu.w = gyr;
  state_imu.a = acc;
  forward_time_ = imu.secs;
  forward_last_imu_ = imu;

  // Offset from IMU to robot origin expressed in the IMU frame.
  const V3 arm = -g_odom_robo.R_ * g_odom_robo.t_;
  state_robot.time = imu.secs;
  state_robot.R = fw_R_.R_ * g_odom_robo.R_;
  state_robot.p = fw_p_ + fw_R_.R_ * arm;
  state_robot.v = fw_v_ + fw_R_.R_ * gyr.cross(arm);
  state_robot.w = g_odom_robo.R_.transpose() * gyr;

  return true;
}


bool ESKF::Predict(const IMUData& sample) {
  if (!validReading(sample) || sample.secs <= last_imu_time_ || sample.secs < last_obs_time_)
    return false;
  if(last_imu_time_ < 0){
    SetImuAnchor(sample);
    return false;
  }

  if (sample.secs - last_imu_time_ > kMaxImuInterval) return false;
  IMUData imu = sample;
  if (current_obs_time_ >= 0. && sample.secs > current_obs_time_) {
    if (current_obs_time_ <= last_imu_time_) return false;
    const scalar alpha = (current_obs_time_ - last_imu_time_) / (sample.secs - last_imu_time_);
    imu = {current_obs_time_, last_imu_.acc + alpha * (sample.acc - last_imu_.acc),
                             last_imu_.gyr + alpha * (sample.gyr - last_imu_.gyr)};
  }
  const double dt = imu.secs - last_imu_time_;
  current_time_ = imu.secs;

  V3 acc = 0.5 * (imu.acc + last_imu_.acc);
  acc = imu_scale_ * acc;
  acc = acc - ba_;
  body_omega_ = 0.5 * (imu.gyr + last_imu_.gyr) - bg_;
  M3 Jr_dt = (dt * RightJacobianSO3(body_omega_, dt)).cast<scalar>();   // J_l(-phi) = J_r(phi)

  M3 R_m3 = R_.R_;
  M3 R_dt = R_m3 * dt;

  F_X f_x = F_X::Identity();
  const M3 step = SO3::Exp_m3(body_omega_, dt);
  f_x.template block<3, 3>(0, 0) = step.transpose();
  f_x.template block<3, 3>(0, 9) = - Jr_dt;
  f_x.template block<3, 3>(3, 6) = M3::Identity() * dt;
  f_x.template block<3, 3>(6, 0) = - R_m3 * SO3::hat(acc) * dt;
  f_x.template block<3, 3>(6, 12) = - R_dt;
  f_x.template block<3, 3>(6, 15) = M3::Identity() * dt;
  

  F_W f_w = F_W::Zero();
  f_w.template block<3, 3>(0, 0) = - Jr_dt;
  f_w.template block<3, 3>(6, 3) = - R_dt;                 // v -> na
  f_w.template block<3, 3>(9, 6) = M3::Identity() * dt;    // ba
  f_w.template block<3, 3>(12, 9) = M3::Identity() * dt;   // bg

  P_ = f_x * P_ * f_x.transpose() + f_w * Q_ * f_w.transpose();

  global_acc_ = R_.R() * acc + g_;
  p_ = p_ + v_ * dt + 0.5 * global_acc_ * dt * dt;
  v_ = v_ + global_acc_ * dt;
  R_ = R_ * SO3(step);

  last_imu_time_ = imu.secs;
  last_imu_ = imu;
  return true;
}


bool ESKF::UpdateObserve(ESKF::ObsFunc obs) {
  // propagated state
  SO3 R_pred = R_;
  V3  p_pred = p_;
  V3  v_pred = v_;
  V3  bg_pred = bg_;
  V3  ba_pred = ba_;
  V3  g_pred = g_;

  M18 P_pred = P_;

  M6 HTVH;
  V6 HTVr;

  const auto reject = [&]() {
    R_ = R_pred;
    p_ = p_pred;
    v_ = v_pred;
    bg_ = bg_pred;
    ba_ = ba_pred;
    g_ = g_pred;
    P_ = P_pred;
    dx_.setZero();
    last_obs_time_ = current_time_;
    resetForward();
    return false;
  };
  if (options_.num_iterations_ < 1) return reject();

  need_converge_ = false;

  for (int iter = 0; iter < options_.num_iterations_; ++iter) {
    if (iter > 2) {
      need_converge_ = true;
    }

    obs(GetKFState(), HTVH, HTVr);
    if (!HTVH.allFinite() || !HTVr.allFinite()) return reject();

    V18 dx_prior = V18::Zero();
    dx_prior.template block<3,1>(0,0)  = (R_pred.inverse() * R_).log_vee();
    dx_prior.template block<3,1>(3,0)  = p_  - p_pred;
    dx_prior.template block<3,1>(6,0)  = v_  - v_pred;
    dx_prior.template block<3,1>(9,0)  = bg_ - bg_pred;
    dx_prior.template block<3,1>(12,0) = ba_ - ba_pred;
    dx_prior.template block<3,1>(15,0) = g_  - g_pred;

    M18 G_prior = M18::Identity();

    M3 J_prior = M3::Identity()
               - 0.5 * SO3::hat(dx_prior.template block<3,1>(0,0));

    G_prior.template block<3,3>(0,0) = J_prior;

    M18 Pk = G_prior * P_pred * G_prior.transpose();
    Pk = (0.5f * (Pk + Pk.transpose())).eval();

    dx_prior = G_prior * dx_prior;

    // Only pose is observed. Whiten its prior S = L L^T and solve in
    // six dimensions, retaining the cross-covariances with all 18 states.
    const M6d S = Pk.topLeftCorner<6,6>().cast<double>();
    Eigen::LLT<M6d> prior(S);
    if (prior.info() != Eigen::Success) return reject();
    const M6d L = prior.matrixL();
    const M6d H = HTVH.cast<double>();
    const Eigen::LLT<M6d> system(M6d::Identity() + L.transpose() * H * L);
    if (system.info() != Eigen::Success) return reject();
    // B = P(:,pose) L^-T. This also works with rank-deficient LiDAR.
    const Eigen::Matrix<double,18,6> B =
        prior.matrixL().solve(Pk.topRows<6>().cast<double>()).transpose();
    const V6d rhs = HTVr.cast<double>() + H * dx_prior.head<6>().cast<double>();
    dx_ = (B * system.solve(L.transpose() * rhs)).cast<scalar>() - dx_prior;
    if (!dx_.allFinite()) return reject();

    Update();

    if (!R_.R_.allFinite() || !p_.allFinite() || !v_.allFinite() ||
        !bg_.allFinite() || !ba_.allFinite() || !g_.allFinite()) return reject();

    if (iter + 1 == options_.num_iterations_ ||
        (dx_.lpNorm<Eigen::Infinity>() < options_.quit_eps_ && iter > 0)) {
      // Form the full posterior only at the last linearization.
      const M6d change = system.solve(M6d::Identity()) - M6d::Identity();
      P_ = (Pk.cast<double>() + B * change * B.transpose()).cast<scalar>();
      break;
    }
  }

  M18 G_reset = M18::Identity();
  M3 J_reset = M3::Identity()
             - 0.5 * SO3::hat(dx_.template block<3,1>(0,0));

  G_reset.template block<3,3>(0,0) = J_reset;

  P_ = G_reset * P_ * G_reset.transpose();

  P_ = (0.5 * (P_ + P_.transpose())).eval();
  if (!P_.allFinite() || P_.diagonal().minCoeff() < 0.) return reject();

  // Remove accumulated single-precision drift before using R^T as R^-1.
  R_.R_ = Quat(R_.R_).normalized().toRotationMatrix();
  dx_.setZero();

  // Without boundary interpolation the state is still at the last real
  // sample. Advancing its clock to the scan end drops part of every interval.
  last_obs_time_ = current_time_;
  resetForward();
  return true;
}

}
