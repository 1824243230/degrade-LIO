#include "super_lio/loop/backend.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <stdexcept>
#include <string>

#include <geometry_msgs/TransformStamped.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <pcl/io/pcd_io.h>
#include <pcl_conversions/pcl_conversions.h>
#include <ros/package.h>
#include <ros/ros.h>
#include <super_lio/CloudPose.h>
#include <tf2_ros/transform_broadcaster.h>

namespace super_loop {
namespace {

geometry_msgs::Pose poseMessage(const Pose& pose) {
  geometry_msgs::Pose out;
  const Eigen::Quaterniond q = Eigen::Quaterniond(pose.linear()).normalized();
  out.position.x = pose.translation().x();
  out.position.y = pose.translation().y();
  out.position.z = pose.translation().z();
  out.orientation.x = q.x();
  out.orientation.y = q.y();
  out.orientation.z = q.z();
  out.orientation.w = q.w();
  return out;
}

bool decode(const super_lio::CloudPose& msg, Frame& frame) {
  const auto& cloud = msg.cloud;
  if (cloud.header.frame_id != "imu" || cloud.is_bigendian || !cloud.width || !cloud.height ||
      cloud.point_step < sizeof(float) || cloud.row_step < size_t(cloud.width) * cloud.point_step ||
      cloud.data.size() != size_t(cloud.row_step) * cloud.height) return false;
  for (const auto* name : {"x", "y", "z", "intensity"}) {
    const auto field = std::find_if(cloud.fields.begin(), cloud.fields.end(),
                                    [&](const auto& f) { return f.name == name; });
    if (field == cloud.fields.end() || field->count != 1 ||
        field->datatype != sensor_msgs::PointField::FLOAT32 ||
        field->offset > cloud.point_step - sizeof(float)) return false;
  }
  const auto& p = msg.pose.position;
  const auto& r = msg.pose.orientation;
  const Eigen::Quaterniond q(r.w, r.x, r.y, r.z);
  if (!std::isfinite(q.squaredNorm()) || q.squaredNorm() < 1e-12) return false;
  frame.odom = Pose::Identity();
  frame.odom.translation() = Eigen::Vector3d(p.x, p.y, p.z);
  frame.odom.linear() = q.normalized().toRotationMatrix();
  if (!frame.odom.matrix().allFinite()) return false;

  pcl::PointCloud<pcl::PointXYZI> points;
  pcl::fromROSMsg(cloud, points);
  frame.cloud.reserve(points.size());
  for (const auto& point : points)
    if (point.getVector3fMap().allFinite()) frame.cloud.emplace_back(point.x, point.y, point.z);
  return !frame.cloud.empty();
}

class LoopNode {
 public:
  explicit LoopNode(const ros::NodeHandle& priv)
      : backend_(loadOptions(priv.param<std::string>(
            "config_file", ros::package::getPath("super_lio") + "/config/loop.yaml"))),
        output_dir_(priv.param<std::string>("output_dir", "")),
        save_map_(priv.param("save_map", false)) {
    if (save_map_ && output_dir_.empty())
      throw std::invalid_argument("save_map requires a new output_dir");
    if (!output_dir_.empty() && std::filesystem::exists(output_dir_))
      throw std::invalid_argument("Refusing to replace existing output_dir " + output_dir_);

    odom_pub_ = node_.advertise<nav_msgs::Odometry>("/lio/pgo/odom", 100);
    path_pub_ = node_.advertise<nav_msgs::Path>("/lio/pgo/path", 1, true);
    map_pub_ = node_.advertise<sensor_msgs::PointCloud2>(
        "/lio/pgo/map", 1, [this](const ros::SingleSubscriberPublisher& subscriber) {
          if (!keyframe_stamps_.empty()) subscriber.publish(mapMessage());
        });
    const auto topic = priv.param<std::string>("input_topic", "/lio/body/cloud_pose");
    input_ = node_.subscribe(topic, 100, &LoopNode::receive, this, ros::TransportHints().tcpNoDelay());
    ROS_INFO_STREAM("SC-PGO listening on " << input_.getTopic());
  }

  void finish() {
    const auto online_loops = backend_.loopCount();
    backend_.finish();
    ROS_INFO_STREAM("SC-PGO frames=" << frames_ << " keyframes=" << backend_.keyframes().size()
                    << " online_loops=" << online_loops << " loops=" << backend_.loopCount()
                    << " skipped=" << skipped_);
    if (output_dir_.empty() || !frames_) return;
    backend_.save(output_dir_);
    if (save_map_) {
      const auto file = std::filesystem::path(output_dir_) / "pgo.pcd";
      const auto cloud = globalCloud();
      if (cloud.empty() || pcl::io::savePCDFileBinary(file.string(), cloud) != 0)
        throw std::runtime_error("Could not save " + file.string());
    }
  }

 private:
  void receive(const super_lio::CloudPose::ConstPtr& msg) {
    const auto stamp = msg->cloud.header.stamp;
    Frame frame;
    frame.stamp = stamp.toSec();
    if ((frames_ && frame.stamp <= last_stamp_.toSec()) || !decode(*msg, frame)) {
      ++skipped_;
      ROS_WARN_THROTTLE(5., "SC-PGO skipped a malformed or out-of-order IMU cloud/pose");
      return;
    }
    const auto loops = backend_.loopCount();
    const bool keyframe = backend_.process(frame);
    const bool closed = backend_.loopCount() != loops;
    last_stamp_ = stamp;
    ++frames_;
    if (keyframe) keyframe_stamps_.push_back(stamp);

    // The front end owns world -> imu. The only additional TF edge is map -> world.
    const Pose correction = backend_.mapFromOdom();
    nav_msgs::Odometry odom;
    odom.header.frame_id = "map";
    odom.header.stamp = stamp;
    odom.child_frame_id = "imu";
    odom.pose.pose = poseMessage(correction * frame.odom);
    odom_pub_.publish(odom);
    const auto tf_pose = poseMessage(correction);
    geometry_msgs::TransformStamped tf;
    tf.header = odom.header;
    tf.child_frame_id = "world";
    tf.transform.translation.x = tf_pose.position.x;
    tf.transform.translation.y = tf_pose.position.y;
    tf.transform.translation.z = tf_pose.position.z;
    tf.transform.rotation = tf_pose.orientation;
    broadcaster_.sendTransform(tf);

    if (keyframe || closed) publishPath(odom.header);
    if (map_pub_.getNumSubscribers() &&
        (closed || (keyframe && (keyframe_stamps_.size() == 1 || frame.stamp - last_map_ >= 5.)))) {
      map_pub_.publish(mapMessage());
      last_map_ = frame.stamp;
    }
    if (closed || frames_ % 100 == 0)
      ROS_INFO_STREAM("SC-PGO frames=" << frames_ << " keyframes=" << keyframe_stamps_.size()
                      << " loops=" << backend_.loopCount());
  }

  void publishPath(const std_msgs::Header& header) {
    const auto& poses = backend_.optimized();
    if (poses.size() != keyframe_stamps_.size())
      throw std::logic_error("Inconsistent optimized keyframe count");
    nav_msgs::Path path;
    path.header = header;
    path.poses.resize(poses.size());
    for (std::size_t i = 0; i < poses.size(); ++i) {
      path.poses[i].header.frame_id = "map";
      path.poses[i].header.stamp = keyframe_stamps_[i];
      path.poses[i].pose = poseMessage(poses[i]);
    }
    path_pub_.publish(path);
  }

  pcl::PointCloud<pcl::PointXYZ> globalCloud() {
    const auto points = backend_.globalMap(.20);
    pcl::PointCloud<pcl::PointXYZ> cloud;
    cloud.reserve(points.size());
    for (const auto& p : points) cloud.emplace_back(p.x(), p.y(), p.z());
    return cloud;
  }

  sensor_msgs::PointCloud2 mapMessage() {
    sensor_msgs::PointCloud2 msg;
    pcl::toROSMsg(globalCloud(), msg);
    msg.header.frame_id = "map";
    msg.header.stamp = last_stamp_;
    return msg;
  }

  ros::NodeHandle node_;
  Backend backend_;
  std::string output_dir_;
  bool save_map_;
  ros::Publisher odom_pub_, path_pub_, map_pub_;
  ros::Subscriber input_;
  tf2_ros::TransformBroadcaster broadcaster_;
  ros::Time last_stamp_;
  std::vector<ros::Time> keyframe_stamps_;
  std::size_t frames_ = 0, skipped_ = 0;
  double last_map_ = 0.;
};

}  // namespace
}  // namespace super_loop

int main(int argc, char** argv) {
  ros::init(argc, argv, "sc_pgo_node");
  try {
    super_loop::LoopNode node(ros::NodeHandle("~"));
    // Keep all mutation in this process's single callback queue.
    ros::spin();
    node.finish();
  } catch (const std::exception& error) {
    ROS_FATAL_STREAM("SC-PGO failed: " << error.what());
    return 1;
  }
  return 0;
}
