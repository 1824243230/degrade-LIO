#include "super_lio/lio/corridor_geometry.h"

#include <Eigen/Geometry>
#include <cmath>
#include <gtest/gtest.h>
#include <limits>
#include <stdexcept>

namespace {
using Geometry = LI2Sup::CorridorGeometry;
using Vec = Eigen::Vector3d;
using Mat = Eigen::Matrix3d;
using Matrix = Geometry::Matrix;
using Vector = Geometry::Vector;

void check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

void sample(Geometry& geometry, const Vec& p, const Vec& n, const Mat& rotation) {
  Vector h;
  h << p.cross(n), rotation * n;
  geometry.add(p, n, h);
}

// Floor, side wall, end wall. The ESKF applies right rotation increments.
Geometry::Result scene(Geometry& geometry, int planes, const Mat& rotation = Mat::Identity(),
                       double scale = 1.0) {
  geometry.begin(2.0 * scale);
  for (int d = 2; d >= 3 - planes; --d) {
    for (int a = -4; a <= 4; ++a) {
      for (int b = -4; b <= 4; ++b) {
        Vec p;
        p[d] = 2.1;
        p[(d + 1) % 3] = .65 * a + .1;
        p[(d + 2) % 3] = .65 * b + .1;
        const Vec n = Vec::Unit(d);
        sample(geometry, scale * p, n, rotation);
        sample(geometry, scale * p, -n, rotation);
      }
    }
  }
  return geometry.analyze();
}

TEST(CorridorGeometry, Scenes) {
  Geometry g;
  auto r = scene(g, 1);
  check(r.valid && r.weak_translation == 2 && r.weak_rotation == 1, "flat floor");
  r = scene(g, 2);
  check(r.valid && r.weak_translation == 1 && r.weak_rotation == 0, "corridor");
  check(r.patches == 162 && std::abs(r.axis.x()) > .99999, "normal sign and patch count");
  const Mat rotation = Eigen::AngleAxisd(.72, Vec(1., 2., 3.).normalized()).toRotationMatrix();
  const auto rotated = scene(g, 2, rotation, 25.);
  check(rotated.valid && rotated.spectrum.isApprox(r.spectrum, 1e-9), "scale invariance");
  check(std::abs(rotated.axis.dot(rotation.col(0))) > .99999, "world translation axis");
  r = scene(g, 3);
  check(r.valid && !r.weak_rotation && !r.weak_translation, "closed room");
  Matrix h = Matrix::Identity();
  Vector b = Vector::Ones();
  g.project(h, b);
  check(h == Matrix::Identity() && b == Vector::Ones(), "full rank must pass through");
}

TEST(CorridorGeometry, InsufficientSupport) {
  Geometry g;
  g.begin();
  for (int i = 0; i < 500; ++i)
    sample(g, Vec(i % 5, .1, 1.), Vec::UnitZ(), Mat::Identity());
  sample(g, Vec(1e25, 0., 1.), Vec::UnitZ(), Mat::Identity());
  sample(g, Vec::Zero(), Vec::Zero(), Mat::Identity());
  sample(g, Vec::Constant(std::numeric_limits<double>::quiet_NaN()), Vec::UnitY(), Mat::Identity());
  auto r = g.analyze();
  check(!r.valid && r.patches == 5, "oversampling cannot create independent support");
  Matrix h = Matrix::Identity();
  Vector b = Vector::Ones();
  g.project(h, b);
  check(h == Matrix::Identity() && b == Vector::Ones(), "invalid estimate changed equations");
  g.begin(0.);
  check(!g.analyze().valid, "invalid length");
}

TEST(CorridorGeometry, IndependentDirections) {
  Geometry g;
  // Each checkerboard subset sees a wall. A small mismatch should give a
  // weak *nonzero* eigenvalue. Larger contradictory directions fail closed.
  for (double angle : {.06, .28}) {
    g.begin();
    const Vec tilted(-std::sin(angle), std::cos(angle), 0.);
    for (int i = -8; i <= 8; ++i) {
      for (int j = -8; j <= 8; ++j) {
        const double u = i * .5 + .125, v = j * .5 + .125;
        sample(g, Vec(u, v, 2.1), Vec::UnitZ(), Mat::Identity());
        if (((i ^ j) & 1) == 0)
          sample(g, Vec(u, 2.1, v), Vec::UnitY(), Mat::Identity());
        const double y = (2.1 - u * tilted.x()) / tilted.y();
        if ((i ^ j ^ int(std::floor(2. * y))) & 1)
          sample(g, Vec(u, y, v), tilted, Mat::Identity());
      }
    }
    const auto r = g.analyze();
    if (angle < .1)
      check(r.valid && r.weak_translation == 1 && r.spectrum[0] > 1e-6, "weak walls");
    else
      check(!r.valid, "inconsistent corridor directions");
  }
}

TEST(CorridorGeometry, Release) {
  Geometry g;
  scene(g, 2);
  g.commit();
  for (int frame = 0; frame < 3; ++frame) {
    for (int iteration = 0; iteration < 5; ++iteration) {
      const auto r = scene(g, 3);
      check(r.weak_translation == (frame < 2 ? 1 : 0), "release must count scans");
      if (frame < 2) check(std::abs(r.axis.x()) > .99999, "held corridor direction changed");
    }
    g.commit();
    g.commit();
  }
  scene(g, 2);
  g.commit();
  g.reset();
  check(!g.result().valid && scene(g, 3).weak_translation == 0, "reset retained old corridor");
}

TEST(CorridorGeometry, Projection) {
  Geometry g;
  scene(g, 2);
  Matrix h = Matrix::Identity();
  h(3, 4) = h(4, 3) = .3;
  Vector b = Vector::Ones(), delta = Vector::Zero();
  delta[3] = .5;
  check(g.project(h, b, delta), "corridor projection failed");
  Matrix expected = Matrix::Identity();
  expected(3, 3) = 0.;
  Vector rhs = Vector::Ones();
  rhs[3] = 0.;
  rhs[4] += .15;
  check(h.isApprox(expected, 1e-9) && b.isApprox(rhs, 1e-9), "projected equations and residual");

  // A single observed strip on the end wall constrains 2*yaw + tx.
  g.begin();
  for (int i = -6; i <= 6; ++i) {
    sample(g, Vec(1., -2., i), Vec::UnitX(), Mat::Identity());
    sample(g, Vec(0., 3., i), Vec::UnitY(), Mat::Identity());
    sample(g, Vec(i, i, 2.), Vec::UnitZ(), Mat::Identity());
  }
  auto r = g.analyze();
  check(r.valid && r.weak_translation == 1 && r.weak_rotation == 0, "coupled weak direction");
  h.setIdentity();
  b.setOnes();
  Vector weak = Vector::Zero();
  weak[2] = -.5;
  weak[3] = 1.;
  check(g.project(h, b), "coupled projection failed");
  check((h * weak).norm() < 1e-9 && std::abs(b.dot(weak)) < 1e-9, "lifted null vector");
  check(h.isApprox(h.transpose()) && h(3, 3) > .1, "loss of observed combinations");
}
}  // namespace
