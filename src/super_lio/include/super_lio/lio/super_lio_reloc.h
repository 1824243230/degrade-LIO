#pragma once

#include "super_lio/lio/super_lio.h"

namespace LI2Sup {

class SuperLIOReLoc : public SuperLIO {
public:
  void init() override;

private:
  bool kf_init() override;
  // init() must load the reference map before any scans can be registered.
  bool map_init() override { return true; }
  void UpdateMap() override;
  void resetRegistration();

  BASIC::CloudPtr reference_map_;
  BASIC::PointCloudType init_observations_;
  BASIC::SE3 initial_pose_;
  bool new_initial_pose_ = false;
  int init_frames_ = 0;
  int update_delay_ = 0;
};

}  // namespace LI2Sup
