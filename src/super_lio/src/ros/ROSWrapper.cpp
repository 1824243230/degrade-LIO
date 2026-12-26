#include "super_lio/ros/ROSWrapper.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <vector>

#include <geometry_msgs/PoseWithCovarianceStamped.h>
#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/package.h>
#include <super_lio/CloudPose.h>

using namespace BASIC;

namespace LI2Sup {
namespace {

std::vector<double> numericArray(const ros::NodeHandle& node, const std::string& key,
                                 std::size_t size, bool required = false) {
  if (!required && !node.hasParam(key)) return std::vector<double>(size, 0.);
  std::vector<double> values;
  if (!node.getParam(key, values) || values.size() != size ||
      !std::all_of(values.begin(), values.end(), [](double x) { return std::isfinite(x); })) {
    throw std::invalid_argument(node.resolveName(key) + " requires " +
                                std::to_string(size) + " finite numbers");
  }
  return values;
}

FrontendOptions loadFrontend(const ros::NodeHandle& node) {
  FrontendOptions f;
  const auto option = [&node](const std::string& name, auto& value) {
    if (node.hasParam(name) && !node.getParam(name, value))
      throw std::invalid_argument("Invalid parameter type for " + node.resolveName(name));
  };
  option("stationary_init", f.stationary_init);
  option("stationary_duration", f.stationary_duration);
  option("stationary_gyro_max", f.stationary_gyro_max);
  option("stationary_acc_std", f.stationary_acc_std);
  option("interpolate_scan_end", f.interpolate_scan_end);
  option("pcl_aligned_closest", f.pcl_aligned_closest);
  option("adaptive_support", f.adaptive_support);
  option("min_plane_spread_ratio", f.min_plane_spread_ratio);
  option("selective_reassoc", f.selective_reassoc);
  option("grazing_noise_m", f.grazing_noise_m);
  option("range_std_m", f.range_std_m);
  option("beam_std_deg", f.beam_std_deg);
  if (!(f.range_std_m >= 0. && std::isfinite(f.range_std_m * f.range_std_m) &&
        f.beam_std_deg >= 0. && f.beam_std_deg < 90.))
    throw std::invalid_argument("Expected non-negative range_std_m and beam_std_deg in [0, 90)");
  option("normal_weight", f.normal_weight);
  option("normal_voxel_size_m", f.normal_voxel_size_m);
  if (!(f.normal_weight >= 0. && std::isfinite(f.normal_weight) &&
        f.normal_voxel_size_m > 0. && std::isfinite(f.normal_voxel_size_m) &&
        std::isfinite(1. / f.normal_voxel_size_m)))
    throw std::invalid_argument("Expected non-negative normal_weight and positive normal_voxel_size_m");
  option("corridor_mode", f.corridor_mode);
  option("corridor_tau_s", f.corridor_tau_s);
  if (!std::isfinite(f.corridor_tau_s) || f.corridor_tau_s < 0. ||
      (f.corridor_tau_s > 0. && (!f.stationary_init || !f.interpolate_scan_end)))
    throw std::invalid_argument("corridor_tau_s requires stationary_init and interpolate_scan_end, or zero to disable");
  if (f.corridor_mode != "off" && f.corridor_mode != "monitor" && f.corridor_mode != "project")
    throw std::invalid_argument("lio/frontend/corridor_mode must be off, monitor or project");
  if (!(f.min_plane_spread_ratio >= 0. && f.min_plane_spread_ratio <= 1.) ||
      !std::isfinite(f.grazing_noise_m) || f.grazing_noise_m < 0.)
    throw std::invalid_argument("Expected plane spread ratio in [0,1] and non-negative grazing noise");
  return f;
}

void loadParameters(const ros::NodeHandle& node) {
  node.param("map/save_map", g_save_map, false);
  node.param("eva/timer", g_time_eva, false);
  node.param("map/if_filter", g_if_filter, false);
  std::filesystem::path map_dir = node.param<std::string>("map/save_map_dir", "map");
  if (map_dir.is_relative()) map_dir = ros::package::getPath("super_lio") / map_dir;
  g_save_map_dir = map_dir.string();
  node.param<std::string>("map/map_name", g_map_name, "default.pcd");
  node.param("map/ds_size", g_map_ds_size, 0.5f);
  if (g_save_map && (g_map_name.empty() || (g_if_filter &&
      !(g_map_ds_size > 0. && std::isfinite(g_map_ds_size) && std::isfinite(1.f / g_map_ds_size)))))
    throw std::invalid_argument("Saving a map requires a filename and a valid filter resolution");
  node.param("map/save_interval", g_pcd_save_interval, 1);

  node.param<std::string>("ros/lidar_topic", g_lidar_topic, "/lidar");
  node.param<std::string>("ros/imu_topic", g_imu_topic, "/imu");
  node.param("sensor/lidar_type", g_lidar_type, 0);
  if (g_lidar_type < LIVOX || g_lidar_type > OUSTER || g_lidar_type == LS16)
    throw std::invalid_argument("Unsupported or missing lio/sensor/lidar_type");
  const double blind = node.param("sensor/blind", 0.);
  const double maxrange = node.param("sensor/maxrange", 100.);
  if (!(blind >= 0. && maxrange > blind && std::isfinite(maxrange)))
    throw std::invalid_argument("Expected 0 <= blind < maxrange");
  g_blind2 = blind * blind;
  g_maxrange2 = maxrange * maxrange;
  node.param("sensor/filter_rate", g_filter_rate, 1);
  node.param("sensor/enable_downsample", g_enable_downsample, true);
  node.param("sensor/voxel_fliter_size", g_voxel_fliter_size, 0.2f);
  node.param("sensor/gravity_norm", g_gravity_norm, 9.81);
  node.param("sensor/imu_type", g_imu_type, 0);
  node.param("sensor/imu_na", g_imu_na, 0.);
  node.param("sensor/imu_ng", g_imu_ng, 0.);
  node.param("sensor/imu_nba", g_imu_nba, 0.);
  node.param("sensor/imu_nbg", g_imu_nbg, 0.);
  if (!(g_gravity_norm > 0. && std::isfinite(g_gravity_norm)))
    throw std::invalid_argument("Expected positive finite gravity_norm");
  for (double variance : {g_imu_na, g_imu_ng, g_imu_nba, g_imu_nbg}) {
    if (!(variance >= 0. && std::isfinite(variance)))
      throw std::invalid_argument("Expected non-negative finite IMU noise variances");
  }
  g_frontend = loadFrontend(ros::NodeHandle(node, "frontend"));
  const std::string limit_key = "backend/max_correction_per_meter";
  g_max_correction_per_meter = 0.;
  if (node.hasParam(limit_key) && (!node.getParam(limit_key, g_max_correction_per_meter) ||
      !(g_max_correction_per_meter >= 0. && g_max_correction_per_meter < 1.)))
    throw std::invalid_argument("Expected lio/backend/max_correction_per_meter in [0, 1)");

  // T_IL stores translation followed by the three columns of the rotation.
  const auto il = numericArray(node, "extrinsic/lidar_imu", 12, true);
  const M3 R_il = Eigen::Map<const Eigen::Matrix3d>(il.data() + 3).cast<scalar>();
  g_lidar_imu = SE3(R_il, V3(il[0], il[1], il[2]));
  const auto robot = numericArray(node, "extrinsic/odom_robo", 6);
  const Eigen::AngleAxisd yaw(robot[5] * M_PI / 180., Eigen::Vector3d::UnitZ());
  const auto rot = yaw * Eigen::AngleAxisd(robot[4] * M_PI / 180., Eigen::Vector3d::UnitY()) *
                   Eigen::AngleAxisd(robot[3] * M_PI / 180., Eigen::Vector3d::UnitX());
  const M3 R_robo = rot.cast<scalar>().toRotationMatrix().transpose();
  g_odom_robo = SE3(R_robo, V3(robot[0], robot[1], robot[2]));
  g_lidar_robo_yaw = yaw.toRotationMatrix().cast<scalar>();

  const int capacity = node.param("hash_map/hash_capacity", 1000000);
  if (capacity < 1) throw std::invalid_argument("Expected positive hash_capacity");
  g_ivox_capacity = capacity;
  node.param("hash_map/vox_resolution", g_ivox_resolution, 0.5f);
  node.param("kf/kf_type", g_kf_type, 0);
  node.param("kf/kf_max_iterations", g_kf_max_iterations, 4);
  node.param("kf/kf_align_gravity", g_kf_align_gravity, true);
  if (!g_kf_align_gravity && g_frontend.corridor_tau_s > 0.)
    throw std::invalid_argument("Corridor correction requires kf_align_gravity for vertical acceleration");
  node.param("kf/kf_quit_eps", g_kf_quit_eps, 0.);
  node.param("submap/submap_resolution", g_submap_resolution, 0.);
  node.param("submap/submap_capacity", g_submap_capacity, 0);

  node.param("output/robot", g_2_robot, false);
  node.param("output/planner", g_planner_enable, false);
  node.param("output/plan_env_world", g_2_plan_env_world, false);
  node.param("output/plan_env_body", g_2_plan_env_body, false);
  node.param("output/ml_map", g_2_ml_map, false);
  node.param("output/map", g_visual_map, false);
  node.param("output/dense", g_visual_dense, false);
  node.param("output/pub_step", g_pub_step, 1);
  if (g_filter_rate < 1 || g_kf_max_iterations < 1 || (g_visual_map && g_pub_step < 1) ||
      !(g_ivox_resolution > 0.) || !std::isfinite(g_ivox_resolution) ||
      !(g_kf_quit_eps >= 0. && std::isfinite(g_kf_quit_eps)))
    throw std::invalid_argument("Invalid scan stride, iterations, publish step or map resolution");

  node.param("relocation/update_map", g_update_map, false);
  const auto pose = numericArray(node, "relocation/init_pose", 6);
  g_init_px = pose[0];
  g_init_py = pose[1];
  g_init_pz = pose[2];
  g_init_roll = pose[3];
  g_init_pitch = pose[4];
  g_init_yaw = pose[5];
}

bool validPoint(double x, double y, double z) {
  const double d2 = x * x + y * y + z * z;
  return d2 > g_blind2 && d2 < g_maxrange2;
}

// PCL only warns about a missing field and can otherwise supply zero times.
// Accept padded point types and signed offsets, including NCLT's microseconds.
bool hasScanFields(const sensor_msgs::PointCloud2& msg) {
  using Field = sensor_msgs::PointField;
  // PCL may copy optional fields such as intensity and range as well.
  // Reject invalid extents before constructing the conversion map.
  constexpr unsigned char sizes[] = {0, 1, 1, 2, 2, 4, 4, 4, 8};
  if (msg.is_bigendian) return false;
  for (const auto& f : msg.fields) {
    if (!f.datatype || f.datatype >= sizeof(sizes) || f.offset >= msg.point_step ||
        std::max(1u, f.count) > (msg.point_step - f.offset) / sizes[f.datatype]) return false;
  }
  const auto has = [&](const char* name, uint8_t type) {
    const auto width = type == Field::FLOAT64 ? 8u : 4u;
    return std::any_of(msg.fields.begin(), msg.fields.end(), [&](const auto& f) {
      return f.name == name && f.datatype == type && f.count == 1 &&
             msg.point_step >= width && f.offset <= msg.point_step - width;
    });
  };
  if (!has("x", Field::FLOAT32) || !has("y", Field::FLOAT32) || !has("z", Field::FLOAT32))
    return false;
  if (g_lidar_type == HESAI16) return has("timestamp", Field::FLOAT64);
  if (g_lidar_type == OUSTER) return has("t", Field::UINT32);
  return has("time", Field::FLOAT32);
}

geometry_msgs::Pose makePose(const V3& p, const M3& rotation) {
  geometry_msgs::Pose pose;
  pose.position.x = p.x();
  pose.position.y = p.y();
  pose.position.z = p.z();
  const Quat q = Quat(rotation).normalized();
  pose.orientation.x = q.x();
  pose.orientation.y = q.y();
  pose.orientation.z = q.z();
  pose.orientation.w = q.w();
  return pose;
}

geometry_msgs::Vector3 makeVector(const V3& v) {
  geometry_msgs::Vector3 msg;
  msg.x = v.x();
  msg.y = v.y();
  msg.z = v.z();
  return msg;
}

sensor_msgs::PointCloud2 makeCloud(const CloudPtr& pc, double time, const std::string& frame) {
  sensor_msgs::PointCloud2 msg;
  pcl::toROSMsg(*pc, msg);
  msg.header.stamp = ros::Time(time);
  msg.header.frame_id = frame;
  return msg;
}

}  // namespace

ROSWrapper::ROSWrapper(bool online) {
  const ros::NodeHandle config("~lio");
  loadParameters(config);
  config.param("sensor/max_point_offset_s", max_point_offset_s_, 1.);
  if (!(max_point_offset_s_ > 0. && std::isfinite(max_point_offset_s_)))
    throw std::invalid_argument("Expected positive finite max_point_offset_s");
  LOG(INFO) << "LiDAR " << LID_TYPE_NAMES[g_lidar_type] << " on " << g_lidar_topic
            << ", IMU on " << g_imu_topic << ", corridor " << g_frontend.corridor_mode
            << ", tau=" << g_frontend.corridor_tau_s << " s, max correction="
            << g_max_correction_per_meter << " m/m, VNC weight=" << g_frontend.normal_weight
            << ", scan normal voxel=" << g_frontend.normal_voxel_size_m << " m";
  if (!online) return;

  const auto transport = ros::TransportHints().tcpNoDelay();
  sub_imu_ = node_.subscribe(g_imu_topic, 500, &ROSWrapper::imuHandler, this, transport);
  if (g_lidar_type == LIVOX)
    sub_lidar_ = node_.subscribe(g_lidar_topic, 20, &ROSWrapper::livoxHandler, this, transport);
  else
    sub_lidar_ = node_.subscribe(g_lidar_topic, 20, &ROSWrapper::stdMsgHandler, this, transport);

  pub_odom_ = node_.advertise<nav_msgs::Odometry>("/lio/odom", 100);
  pub_imu_odom_ = node_.advertise<nav_msgs::Odometry>("/lio/imu/odom", 10);
  pub_robo_odom_ = node_.advertise<nav_msgs::Odometry>("/lio/robo/odom", 10);
  pub_path_ = node_.advertise<nav_msgs::Path>("/lio/path", 10);
  pub_cloud_world_ = node_.advertise<sensor_msgs::PointCloud2>("/lio/cloud_world", 10);
  pub_body_pose_ = node_.advertise<super_lio::CloudPose>("/lio/body/cloud_pose", 20);
  if (g_2_robot)
    pub_uav_ = node_.advertise<geometry_msgs::PoseStamped>("/mavros/vision_pose/pose", 10);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>();
}

void ROSWrapper::imuHandler(const sensor_msgs::ImuConstPtr& msg) {
  const auto& acc = msg->linear_acceleration;
  const auto& gyr = msg->angular_velocity;
  const IMUData data{msg->header.stamp.toSec(), V3(acc.x, acc.y, acc.z), V3(gyr.x, gyr.y, gyr.z)};
  if (!data.acc.allFinite() || !data.gyr.allFinite() || data.secs == last_timestamp_imu_) return;
  if (data.secs < last_timestamp_imu_) {
    ROS_WARN_THROTTLE(5., "Ignoring out-of-order IMU samples. Restart the node for a new bag playback.");
    return;
  }
  if (imu_buffer_.size() >= 4096) {
    ROS_WARN_THROTTLE(5., "IMU queue full. Dropping oldest sample. Check LiDAR timestamps.");
    imu_buffer_.pop_front();
  }
  imu_buffer_.push_back(data);
  last_timestamp_imu_ = data.secs;

  DynamicState imu_state, robo_state;
  if (!pub_imu_odom_ || !eskf_ || !eskf_->Predict(data, imu_state, robo_state)) return;
  if (g_frontend.corridor_tau_s > 0.) {
    for (auto* state : {&imu_state, &robo_state}) {
      state->R = world_from_local_.R_ * state->R;
      state->p = world_from_local_ * state->p;
      state->v = world_from_local_.R_ * state->v;
    }
  }
  nav_msgs::Odometry odom;
  odom.header.stamp = msg->header.stamp;
  odom.header.frame_id = "world";
  odom.child_frame_id = "imu";
  odom.pose.pose = makePose(imu_state.p, imu_state.R);
  odom.twist.twist.linear = makeVector(imu_state.R.transpose() * imu_state.v);
  odom.twist.twist.angular = makeVector(imu_state.w);
  pub_imu_odom_.publish(odom);

  nav_msgs::Odometry robot;
  robot.header = odom.header;
  robot.child_frame_id = "robot";
  robot.pose.pose = makePose(robo_state.p, robo_state.R);
  robot.twist.twist.linear = makeVector(robo_state.R.transpose() * robo_state.v);
  robot.twist.twist.angular = makeVector(robo_state.w);
  pub_robo_odom_.publish(robot);
}

void ROSWrapper::enqueueScan(LidarData&& lidar) {
  if (lidar.pc->empty() || !std::isfinite(lidar.end_time) ||
      lidar.end_time <= last_timestamp_lidar_) return;
  if (lidar_buffer_.size() >= 64) {
    ROS_WARN_THROTTLE(5., "LiDAR queue full. Dropping oldest scan. Check IMU timestamps.");
    lidar_buffer_.pop_front();
  }
  lidar_buffer_.push_back(std::move(lidar));
}

void ROSWrapper::livoxHandler(const livox_ros_driver::CustomMsgConstPtr& msg) {
  if (msg->point_num < 10 || msg->point_num != msg->points.size()) return;
  LidarData lidar;
  lidar.pc.reset(new pcl::PointCloud<PointXTZIT>());
  lidar.pc->reserve(msg->point_num / g_filter_rate + 1);
  lidar.start_time = msg->header.stamp.toSec();
  lidar.end_time = lidar.start_time;
  for (std::size_t i = 0; i < msg->points.size(); i += g_filter_rate) {
    const auto& pt = msg->points[i];
    const auto tag = pt.tag & 0x30;
    if ((tag != 0x10 && tag != 0x00) || !validPoint(pt.x, pt.y, pt.z)) continue;
    const double offset = pt.offset_time * 1e-9;
    if (offset > max_point_offset_s_) {
      ROS_WARN_THROTTLE(5., "Livox offset exceeds max_point_offset_s. Dropping scan.");
      return;
    }
    lidar.pc->emplace_back(pt.x, pt.y, pt.z, pt.reflectivity, offset);
    lidar.end_time = std::max(lidar.end_time, lidar.start_time + offset);
  }
  enqueueScan(std::move(lidar));
}

void ROSWrapper::stdMsgHandler(const sensor_msgs::PointCloud2ConstPtr& msg) {
  if (!msg->width || !msg->height || !msg->point_step ||
      msg->data.size() != std::size_t(msg->row_step) * msg->height ||
      msg->row_step < std::size_t(msg->width) * msg->point_step) return;
  if (!hasScanFields(*msg)) {
    ROS_ERROR_THROTTLE(5., "PointCloud2 is missing valid XYZ or per-point time fields for %s",
                       LID_TYPE_NAMES[g_lidar_type].c_str());
    return;
  }

  LidarData lidar;
  lidar.start_time = msg->header.stamp.toSec();
  lidar.pc.reset(new pcl::PointCloud<PointXTZIT>());
  lidar.pc->reserve(std::size_t(msg->width) * msg->height / g_filter_rate + 1);
  double duration = 0.;
  bool invalid_time = false;
  const auto append = [&](const auto& pt, float intensity, double offset) {
    if (!validPoint(pt.x, pt.y, pt.z) || !std::isfinite(offset)) return;
    if (std::abs(offset) > max_point_offset_s_) {
      invalid_time = true;
      return;
    }
    lidar.pc->emplace_back(pt.x, pt.y, pt.z, intensity, offset);
    // Packet order within the scan need not be monotone.
    duration = std::max(duration, offset);
  };

  switch (g_lidar_type) {
    case HESAI16: {
      pcl::PointCloud<hesai_ros::Point> cloud;
      pcl::fromROSMsg(*msg, cloud);
      if (cloud.empty() || !std::isfinite(cloud.front().timestamp)) return;
      lidar.start_time = cloud.front().timestamp;
      for (std::size_t i = 0; i < cloud.size(); i += g_filter_rate)
        append(cloud[i], cloud[i].intensity, cloud[i].timestamp - lidar.start_time);
      break;
    }
    case VEL_NCLT: {
      pcl::PointCloud<NCLT::Point> cloud;
      pcl::fromROSMsg(*msg, cloud);
      for (std::size_t i = 0; i < cloud.size(); i += g_filter_rate)
        append(cloud[i], 1.f, cloud[i].time * 1e-6);
      break;
    }
    case VELO16:
    case VELO32: {
      pcl::PointCloud<velodyne_ros::Point> cloud;
      pcl::fromROSMsg(*msg, cloud);
      for (std::size_t i = 0; i < cloud.size(); i += g_filter_rate)
        append(cloud[i], cloud[i].intensity, cloud[i].time);
      break;
    }
    case OUSTER: {
      pcl::PointCloud<ouster_ros::Point> cloud;
      pcl::fromROSMsg(*msg, cloud);
      for (std::size_t i = 0; i < cloud.size(); i += g_filter_rate)
        append(cloud[i], cloud[i].intensity, cloud[i].t * 1e-9);
      break;
    }
    default:
      return;
  }
  if (invalid_time) {
    ROS_WARN_THROTTLE(5., "Point time exceeds max_point_offset_s. Dropping scan. Check time units.");
    return;
  }
  lidar.end_time = lidar.start_time + duration;
  enqueueScan(std::move(lidar));
}

bool ROSWrapper::sync_measure(MeasureGroup& meas) {
  while (!lidar_buffer_.empty() && lidar_buffer_.front().end_time <= last_timestamp_lidar_)
    lidar_buffer_.pop_front();
  if (lidar_buffer_.empty() || imu_buffer_.empty() ||
      last_timestamp_imu_ < lidar_buffer_.front().end_time) return false;

  meas.lidar = std::move(lidar_buffer_.front());
  lidar_buffer_.pop_front();
  last_timestamp_lidar_ = meas.lidar.end_time;
  meas.imu.clear();
  meas.scan_end_imu.reset();
  while (!imu_buffer_.empty() && imu_buffer_.front().secs <= meas.lidar.end_time) {
    meas.imu.push_back(imu_buffer_.front());
    imu_buffer_.pop_front();
  }
  if (g_frontend.interpolate_scan_end && !meas.imu.empty() && !imu_buffer_.empty() &&
      meas.imu.back().secs < meas.lidar.end_time) {
    // Keep the next real sample queued. Only the boundary value belongs to this scan.
    const auto& left = meas.imu.back();
    const auto& right = imu_buffer_.front();
    if (right.secs - left.secs > kMaxImuInterval) {
      ROS_WARN_THROTTLE(5., "Skipping scan ending inside an IMU outage over 200 ms.");
      return false;
    }
    const double t = meas.lidar.end_time;
    const scalar alpha = (t - left.secs) / (right.secs - left.secs);
    meas.scan_end_imu = IMUData{t, left.acc + alpha * (right.acc - left.acc),
                                  left.gyr + alpha * (right.gyr - left.gyr)};
  }

  return !meas.imu.empty();
}

void ROSWrapper::replayPendingImu() {
  // After a scan correction the high-rate predictor is back at the scan
  // boundary. Reintegrate callbacks already received beyond it, silently.
  if (!pub_imu_odom_ || !eskf_) return;
  DynamicState imu, robot;
  for (const auto& sample : imu_buffer_) eskf_->Predict(sample, imu, robot);
}

void ROSWrapper::pub_odom(const NavState& state) {
  nav_msgs::Odometry odom;
  odom.header.frame_id = "world";
  odom.header.stamp = ros::Time(state.timestamp);
  odom.child_frame_id = "imu";
  odom.pose.pose = makePose(state.p, state.R.R_);
  odom.twist.twist.linear = makeVector(state.R.R_.transpose() * state.v);
  pub_odom_.publish(odom);

  const V3 robo_position = state.R.R_ * (-g_odom_robo.R_ * g_odom_robo.t_) + state.p;
  if (g_2_robot) {
    geometry_msgs::PoseStamped uav;
    uav.header = odom.header;
    uav.pose = makePose(robo_position, state.R.R_ * g_odom_robo.R_);
    pub_uav_.publish(uav);
  }

  if ((last_path_point_ - robo_position).norm() > 0.1) {
    path_.header = odom.header;
    geometry_msgs::PoseStamped point;
    point.header = odom.header;
    point.pose = odom.pose.pose;
    path_.poses.push_back(point);
    pub_path_.publish(path_);
    last_path_point_ = robo_position;
  }

  geometry_msgs::TransformStamped tf;
  tf.header = odom.header;
  tf.child_frame_id = odom.child_frame_id;
  tf.transform.translation = makeVector(state.p);
  tf.transform.rotation = odom.pose.pose.orientation;
  tf_broadcaster_->sendTransform(tf);
}

void ROSWrapper::pub_cloud_world(const CloudPtr& pc, double time) {
  pub_cloud_world_.publish(makeCloud(pc, time, "world"));
}

void ROSWrapper::pub_cloud2planner(const CloudPtr& pc, double time) {
  if (!pub_planner_)
    pub_planner_ = node_.advertise<sensor_msgs::PointCloud2>("/lio/robo/cloud_world", 10);
  pub_planner_.publish(makeCloud(pc, time, "world"));
}

void ROSWrapper::pub_cloud_body_pose(const CloudPtr& pc, const NavState& state) {
  if (!pub_body_pose_ || pub_body_pose_.getNumSubscribers() == 0) return;
  super_lio::CloudPose msg;
  msg.cloud = makeCloud(pc, state.timestamp, "imu");
  msg.pose = makePose(state.p, state.R.R_);
  pub_body_pose_.publish(msg);
}

void ROSWrapper::pub_cloud_world_pose(const CloudPtr& pc, const NavState& state) {
  if (!pub_world_pose_)
    pub_world_pose_ = node_.advertise<super_lio::CloudPose>("/lio/world/cloud_pose", 10);
  super_lio::CloudPose msg;
  msg.cloud = makeCloud(pc, state.timestamp, "world");
  msg.pose = makePose(state.p, state.R.R_);
  pub_world_pose_.publish(msg);
}

void ROSWrapper::pub_processing_time(double time, double current_time, double mean_time, double std_time) {
  if (!pub_time_)
    pub_time_ = node_.advertise<geometry_msgs::PoseStamped>("/lio/processing_time", 10);
  geometry_msgs::PoseStamped msg;
  msg.header.stamp = ros::Time(time);
  msg.pose.position.x = current_time;
  msg.pose.position.y = mean_time;
  msg.pose.position.z = std_time;
  pub_time_.publish(msg);
}

void ROSWrapper::set_global_map(const CloudPtr& global_map) {
  // A latched publisher also serves RViz instances that connect after initialization.
  pub_global_map_ = node_.advertise<sensor_msgs::PointCloud2>("/lio/global_map", 1, true);
  pub_global_map_.publish(makeCloud(global_map, ros::Time::now().toSec(), "world"));
}

void ROSWrapper::set_initial_data(SE3& init_pose, bool& flg_get_init_guess, bool flg_finish_init) {
  if (flg_finish_init) {
    sub_initial_pose_.shutdown();
    return;
  }
  sub_initial_pose_ = node_.subscribe<geometry_msgs::PoseWithCovarianceStamped>(
      "/initialpose", 1, [&init_pose, &flg_get_init_guess](
          const geometry_msgs::PoseWithCovarianceStampedConstPtr& msg) {
        const auto& pose = msg->pose.pose;
        const auto& q = pose.orientation;
        const Quat rotation(q.w, q.x, q.y, q.z);
        const V3 translation(pose.position.x, pose.position.y, pose.position.z);
        if (!rotation.coeffs().allFinite() || rotation.norm() < 1e-6 || !translation.allFinite()) return;
        init_pose = SE3(rotation.normalized().toRotationMatrix(), translation);
        flg_get_init_guess = true;
        LOG(INFO) << "Received initial position " << translation.transpose();
      });
}

}  // namespace LI2Sup
