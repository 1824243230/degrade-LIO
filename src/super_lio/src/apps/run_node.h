#pragma once

#include <ros/ros.h>
#include "super_lio/ros/ROSWrapper.h"

namespace LI2Sup {

template <class Estimator>
int runNode(int argc, char** argv, const char* name) {
  ros::init(argc, argv, name);
  google::InitGoogleLogging(argv[0]);
  FLAGS_logtostderr = true;
  try {
    ros::NodeHandle node;
    auto wrapper = std::make_shared<ROSWrapper>();
    Estimator lio;
    lio.setROSWrapper(wrapper);
    lio.init();

    // Sensor callbacks and estimation share a single callback queue.
    auto timer = node.createWallTimer(ros::WallDuration(0.002),
                                      [&lio](const ros::WallTimerEvent&) { lio.process(); });
    ros::spin();
    lio.saveMap();
    lio.printTimeRecord();
  } catch (const std::exception& error) {
    ROS_FATAL_STREAM(error.what());
    return 1;
  }
  return 0;
}

}  // namespace LI2Sup
