#pragma once

#include <Eigen/Core>
#include <array>
#include <cstddef>
#include <vector>

namespace LI2Sup {

// LiDAR-only observability, in the ESKF's [body rotation, world translation]
// coordinates. Supply each accepted correspondence once per linearization.
class CorridorGeometry {
public:
  using Vector = Eigen::Matrix<double, 6, 1>;
  using Matrix = Eigen::Matrix<double, 6, 6>;
  struct Result {
    bool valid = false;
    int weak_translation = 0;
    int weak_rotation = 0;
    std::size_t patches = 0;
    Eigen::Vector3d axis = Eigen::Vector3d::Zero();  // World axis for one weak translation.
    Eigen::Vector3d spectrum = Eigen::Vector3d::Zero();
  };

  void begin(double rotation_length = 2.0);
  void add(const Eigen::Vector3d& point_body, const Eigen::Vector3d& normal_body,
           const Vector& jacobian);
  const Result& analyze();
  const Result& result() const { return result_; }

  // delta is the linearization pose minus the prediction, in error coordinates.
  // A failed estimate leaves the LiDAR equations unchanged.
  bool project(Matrix& information, Vector& rhs, const Vector& delta = Vector::Zero()) const;

  // Only the final linearization of a scan advances the release counter.
  void commit();
  void reset();

private:
  struct Sample {
    std::array<int, 4> key;
    Eigen::Vector3d normal;
    Vector row;
  };
  std::vector<Sample> samples_;
  double length_ = 2.0;
  Result result_;
  Matrix projection_ = Matrix::Identity();
  Eigen::Matrix3d weak_axes_ = Eigen::Matrix3d::Identity();
  Eigen::Matrix3d previous_axes_ = Eigen::Matrix3d::Identity();
  int previous_dimension_ = 0;
  int recovered_frames_ = 0;
  int next_recovered_frames_ = 0;
  bool pending_ = false;
};

}  // namespace LI2Sup
