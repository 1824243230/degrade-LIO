#pragma once

#include <Eigen/Geometry>
#include <vector>

namespace super_loop {

using Cloud = std::vector<Eigen::Vector3f>;
using Pose = Eigen::Isometry3d;
using Matrix6 = Eigen::Matrix<double, 6, 6>;

}  // namespace super_loop
