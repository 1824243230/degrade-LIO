// Replay the decoded Hawkins bag through the production callbacks and ESKF.
#include "super_lio/lio/super_lio.h"
#include "super_lio/loop/frame_io.h"

#include <ros/ros.h>
#include <rosbag/bag.h>
#include <rosbag/view.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <numeric>
#include <stdexcept>
#include <vector>

namespace {
using namespace LI2Sup;

double scanEnd(const sensor_msgs::PointCloud2& scan) {
  using Field = sensor_msgs::PointField;
  constexpr const char* names[] = {"x", "y", "z", "intensity", "ring", "time"};
  constexpr unsigned offsets[] = {0, 4, 8, 12, 16, 18};
  if (scan.is_bigendian || scan.height != 1 || !scan.width || scan.point_step != 22 ||
      scan.data.size() != scan.row_step || scan.row_step != std::size_t(scan.width) * 22 ||
      scan.fields.size() != 6)
    throw std::runtime_error("expected a decoded Hawkins Velodyne scan");
  for (std::size_t i = 0; i < scan.fields.size(); ++i) {
    const auto& field = scan.fields[i];
    if (field.name != names[i] || field.count != 1 || field.offset != offsets[i] ||
        field.datatype != (i == 4 ? Field::UINT16 : Field::FLOAT32))
      throw std::runtime_error("unexpected Hawkins point fields");
  }
  // Adjacent packets can overlap, so the final point need not be the latest.
  float duration = 0.f;
  for (std::size_t i = 18; i < scan.data.size(); i += scan.point_step) {
    float seconds;
    std::memcpy(&seconds, scan.data.data() + i, sizeof(seconds));
    if (!(seconds >= 0.f && seconds <= .2f))
      throw std::runtime_error("invalid Velodyne time in seconds");
    duration = std::max(duration, seconds);
  }
  if (duration < .05f) throw std::runtime_error("unexpectedly short Velodyne scan");
  return scan.header.stamp.toSec() + duration;
}

class ReplayInput final : public ROSWrapper {
public:
  ReplayInput() : ROSWrapper(false) {}
  std::size_t imus = 0, scans = 0;
  double last_imu = 0., scan_end = 0.;

  void feed(const rosbag::MessageInstance& record) {
    if (record.getTopic() == g_imu_topic) {
      const auto msg = record.instantiate<sensor_msgs::Imu>();
      if (!msg) throw std::runtime_error("expected sensor_msgs/Imu on " + g_imu_topic);
      for (const auto* v : {&msg->linear_acceleration, &msg->angular_velocity}) {
        if (!std::isfinite(v->x) || !std::isfinite(v->y) || !std::isfinite(v->z))
          throw std::runtime_error("nonfinite IMU sample");
      }
      last_imu = msg->header.stamp.toSec();
      imuHandler(msg);
      ++imus;
    } else {
      const auto msg = record.instantiate<sensor_msgs::PointCloud2>();
      if (!msg) throw std::runtime_error("expected sensor_msgs/PointCloud2 on " + g_lidar_topic);
      scan_end = scanEnd(*msg);
      stdMsgHandler(msg);
      ++scans;
    }
  }
};

class ReplayLIO final : public SuperLIO {
public:
  explicit ReplayLIO(std::ostream& poses, const char* cache) : poses_(poses) {
    if (cache) {
      frames_.exceptions(std::ios::failbit | std::ios::badbit);
      frames_.open(cache, std::ios::binary);
      frames_.write("SLIOFR01", 8);
    }
  }
  void finish() { if (frames_.is_open()) frames_.close(); }
  std::size_t processed = 0, invalid = 0, weak = 0, rejected = 0;
  std::size_t normal_frames = 0, normal_matches = 0;

private:
  void Output() override {
    if (correction_frozen_) throw std::runtime_error("incomplete inertial correction during replay");
    const auto& state = output_state_;
    const auto& rotation = state.R.R_;
    if (!std::isfinite(state.timestamp) || state.timestamp <= last_stamp_ ||
        !state.p.allFinite() || !rotation.allFinite() ||
        !rotation.isUnitary(1e-2f) || rotation.determinant() <= 0.)
      throw std::runtime_error("invalid or non-monotone pose after " +
                               std::to_string(processed) + " outputs");
    last_stamp_ = state.timestamp;
    Eigen::Quaterniond q(rotation.cast<double>());
    q.normalize();
    poses_ << state.timestamp << ' ' << state.p.x() << ' ' << state.p.y() << ' '
           << state.p.z() << ' ' << q.x() << ' ' << q.y() << ' ' << q.z() << ' ' << q.w() << '\n';
    ++processed;
    normal_frames += normal_matches_ > 0;
    normal_matches += normal_matches_;
    if (g_frontend.corridor_mode != "off") {
      const auto& r = corridor_geometry_.result();
      if (!r.valid) ++invalid;
      else if (r.weak_translation || r.weak_rotation) ++weak;
    }
    if (!map_allowed_) ++rejected;
    if (frames_.is_open() && map_allowed_) {
      super_loop::Frame f{state.timestamp, super_loop::Pose::Identity(), {}};
      f.odom.translation() = state.p.cast<double>();
      f.odom.linear() = BASIC::Quat(rotation).normalized().cast<double>().normalized().toRotationMatrix();
      f.cloud.reserve(scan_undistort_full_->size());
      for (const auto& p : *scan_undistort_full_) f.cloud.push_back(p.getVector3fMap());
      super_loop::writeFrame(frames_, f);
    }
  }

  std::ostream& poses_;
  std::ofstream frames_;
  double last_stamp_ = 0.;
};

void replay(const char* bag_path, const char* tum_path, const char* cache) {
  if (cache && (std::filesystem::exists(cache) ||
                std::filesystem::weakly_canonical(cache) == std::filesystem::weakly_canonical(tum_path)))
    throw std::runtime_error("Choose a new, separate scan cache file");
  if (std::filesystem::exists(tum_path) && std::filesystem::equivalent(bag_path, tum_path))
    throw std::runtime_error("output would overwrite input");
  auto input = std::make_shared<ReplayInput>();
  if (g_lidar_type != VELO16 && g_lidar_type != VELO32)
    throw std::runtime_error("Hawkins needs a Velodyne configuration");
  rosbag::Bag bag(bag_path, rosbag::bagmode::Read);
  const std::vector<std::string> topics{g_imu_topic, g_lidar_topic};
  rosbag::View view(bag, rosbag::TopicQuery(topics));
  g_save_map = false;  // This test only writes the requested trajectory.
  std::ofstream poses(tum_path);
  poses.exceptions(std::ios::failbit | std::ios::badbit);
  poses << std::fixed << std::setprecision(9);
  ReplayLIO lio(poses, cache);
  lio.setROSWrapper(input);
  lio.init();
  using Clock = std::chrono::steady_clock;
  std::vector<double> frame_ms;
  for (const auto& record : view) {
    if (!ros::ok()) throw std::runtime_error("replay interrupted");
    input->feed(record);
    const auto before = lio.processed;
    const auto start = Clock::now();
    lio.process();
    if (lio.processed != before)
      frame_ms.push_back(std::chrono::duration<double, std::milli>(Clock::now() - start).count());
  }
  poses.close();
  lio.finish();
  std::cerr << "imus=" << input->imus << " scans=" << input->scans
            << " processed=" << lio.processed << " invalid=" << lio.invalid
            << " weak=" << lio.weak << " rejected=" << lio.rejected
            << " normal_frames=" << lio.normal_frames << " normal_matches=" << lio.normal_matches << '\n';
  if (!input->imus || !input->scans || input->last_imu < input->scan_end)
    throw std::runtime_error("missing decoded scans or IMU coverage through the last scan");
  if (!lio.processed) throw std::runtime_error("no poses produced");
  // Time only calls that produced an output, excluding bag I/O and decoding.
  std::sort(frame_ms.begin(), frame_ms.end());
  std::cerr << "process_ms mean="
            << std::accumulate(frame_ms.begin(), frame_ms.end(), 0.) / frame_ms.size()
            << " p50=" << frame_ms[frame_ms.size() / 2]
            << " p95=" << frame_ms[std::size_t(std::ceil(.95 * frame_ms.size())) - 1]
            << " max=" << frame_ms.back() << '\n';
}
}  // namespace

int main(int argc, char** argv) {
  try {
    google::InitGoogleLogging(argv[0]);
    FLAGS_logtostderr = true;
    ros::init(argc, argv, "hawkins_replay", ros::init_options::NoRosout);
    if (argc != 3 && argc != 4) {
      std::cerr << "Usage: hawkins_replay livo.bag poses.tum [new_cache.lioframes]\n";
      return 2;
    }
    replay(argv[1], argv[2], argc == 4 ? argv[3] : nullptr);
  } catch (const std::exception& error) {
    std::cerr << "hawkins_replay: " << error.what() << '\n';
    return 1;
  }
  return 0;
}
