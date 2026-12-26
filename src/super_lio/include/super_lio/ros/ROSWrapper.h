#pragma once

#include <deque>
#include <memory>

#include <livox_ros_driver/CustomMsg.h>
#include <nav_msgs/Path.h>
#include <ros/node_handle.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf2_ros/transform_broadcaster.h>

#include "basic/logs.h"
#include "super_lio/lio/ESKF.h"

namespace LI2Sup {

class ROSWrapper {
public:
  using Ptr = std::shared_ptr<ROSWrapper>;

  // Offline bag replay feeds the same callbacks without opening topic connections.
  explicit ROSWrapper(bool online = true);
  bool sync_measure(MeasureGroup& meas);
  void replayPendingImu();

  void setESKF(const ESKF::Ptr& eskf) { eskf_ = eskf; }
  void setWorldFromLocal(const BASIC::SE3& transform) { world_from_local_ = transform; }

  void clear() {
    lidar_buffer_.clear();
    imu_buffer_.clear();
    last_timestamp_imu_ = -1.;
    last_timestamp_lidar_ = -1.;
  }

  void pub_odom(const NavState& state);
  void pub_cloud_world(const BASIC::CloudPtr& pc, double time);
  void pub_cloud2planner(const BASIC::CloudPtr& pc, double time);
  void pub_cloud_world_pose(const BASIC::CloudPtr& pc, const NavState& state);
  void pub_cloud_body_pose(const BASIC::CloudPtr& pc, const NavState& state);
  void pub_processing_time(double time, double current_time, double mean_time, double std_time);

  void set_global_map(const BASIC::CloudPtr& global_map);
  void set_initial_data(BASIC::SE3& init_pose, bool& flg_get_init_guess, bool flg_finish_init = false);

protected:
  void imuHandler(const sensor_msgs::ImuConstPtr& msg);
  void livoxHandler(const livox_ros_driver::CustomMsgConstPtr& msg);
  void stdMsgHandler(const sensor_msgs::PointCloud2ConstPtr& msg);

private:
  void enqueueScan(LidarData&& lidar);
  double max_point_offset_s_ = 1.;
  ros::NodeHandle node_;
  ros::Subscriber sub_imu_, sub_lidar_, sub_initial_pose_;
  ros::Publisher pub_odom_, pub_imu_odom_, pub_robo_odom_, pub_path_, pub_cloud_world_;
  ros::Publisher pub_uav_, pub_global_map_, pub_planner_, pub_world_pose_, pub_body_pose_, pub_time_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  nav_msgs::Path path_;
  BASIC::V3 last_path_point_ = BASIC::V3(0, 0, -100);

  std::deque<IMUData> imu_buffer_;
  std::deque<LidarData> lidar_buffer_;
  double last_timestamp_imu_ = -1.;
  double last_timestamp_lidar_ = -1.;
  ESKF::Ptr eskf_;
  BASIC::SE3 world_from_local_;
};

}  // namespace LI2Sup
