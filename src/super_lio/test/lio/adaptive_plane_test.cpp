#include <pcl/io/pcd_io.h>
#include <tbb/parallel_for.h>

#include <array>
#include <cmath>
#include <gtest/gtest.h>
#include <limits>
#include <stdexcept>

#include "super_lio/mapping/OctVoxMap.hpp"

namespace {
using Map = LI2Sup::OctVoxMap<Eigen::Vector3f, float>;
using Plane = std::array<double, 4>;

TEST(OctVoxMap, CapacityAndRecency) {
  Map map({.5f, 2});
  map.insert({{-1, 0, 0}, {0, 0, 0}, {-1, 0, 0}, {1, 0, 0}});
  std::vector<float> points;
  map.getMap(points);
  EXPECT_EQ(points, (std::vector<float>{1, 0, 0, -1, 0, 0}));
  map.SetOptions({.5f, 1});
  map.getMap(points);
  EXPECT_EQ(points, (std::vector<float>{1, 0, 0}));
  map.insert({{2, 0, 0}});
  map.getMap(points);
  EXPECT_EQ(points, (std::vector<float>{2, 0, 0}));
}

TEST(OctVoxMap, ReplaceAndClearCancelPendingInsertDelay) {
  Map map;
  std::vector<float> points;
  map.resetMap({-4, 1, 1});
  map.resetMap({4, 0, 0});
  EXPECT_THROW(map.resetMap({1, 2}), std::invalid_argument);
  map.getMap(points);
  EXPECT_EQ(points, (std::vector<float>{4, 0, 0}));
  map.resetMap({});
  map.getMap(points);
  EXPECT_TRUE(points.empty());
  map.insert({{3, 0, 0}});
  map.getMap(points);
  EXPECT_EQ(points, (std::vector<float>{3, 0, 0}));
}

TEST(OctVoxMap, FailedSaveKeepsThePreviousMap) {
  std::string dir = (std::filesystem::temp_directory_path() / "octvox_XXXXXX").string();
  ASSERT_NE(mkdtemp(dir.data()), nullptr);
  Map map;
  map.insert({{1, 2, 3}});
  const auto path = dir + "/sub/map.pcd";
  map.saveMap(path);
  EXPECT_THROW(map.saveMap(dir + "/sub"), std::filesystem::filesystem_error);
  map.clear();
  EXPECT_THROW(map.saveMap(path), std::runtime_error);
  pcl::PointCloud<pcl::PointXYZ> cloud;
  ASSERT_EQ(pcl::io::loadPCDFile(path, cloud), 0);
  ASSERT_EQ(cloud.size(), 1u);
  EXPECT_EQ(cloud.front().x, 1.f);
  EXPECT_EQ(std::distance(std::filesystem::directory_iterator(dir),
                          std::filesystem::directory_iterator()), 1);
  std::filesystem::remove_all(dir);
}

TEST(OctVoxMap, CopyOwnsItsIndexAndDefaultResolutionMatchesBothQueries) {
  Map original;
  original.insert({{-4.25f, 0, 0}});
  const Map copy(original);
  original.insert({{-4.20f, 0, 0}});
  Map::KNNHeapType heap;
  copy.getTopK({-4.25f, 0, 0}, heap);
  ASSERT_EQ(heap.count, 1);
  EXPECT_EQ(heap.points_[0].x(), -4.25f);
  heap.reset();
  copy.getTopK_VN({-4.25f, 0, 0}, heap);
  ASSERT_EQ(heap.count, 1);
  EXPECT_EQ(heap.points_[0].x(), -4.25f);
}

TEST(OctVoxMap, SearchBoundScalesWithResolution) {
  Map map({.2f, 10});
  map.insert({{-.09f, .05f, .05f}, {.001f, .05f, .05f}, {.001f, -.098f, .05f},
              {.001f, .05f, .195f}, {.001f, .05f, -.095f}, {.201f, .05f, .05f}});
  // Five points are in the first search group, but the sixth is closer.
  Map::KNNHeapType heap;
  map.getTopK({.099f, .05f, .05f}, heap);
  ASSERT_EQ(heap.count, 5);
  EXPECT_LT(heap.max_dist2(), .18f * .18f);
}

TEST(OctVoxMap, RejectInvalidCoordinatesBeforeIndexing) {
  Map map;
  const float bad = std::numeric_limits<float>::quiet_NaN();
  const float huge = std::numeric_limits<float>::max();
  map.insert({{bad, 0, 0}, {huge, 0, 0}, {-.1f, 0, 0}});
  std::vector<float> points;
  map.getMap(points);
  EXPECT_EQ(points, (std::vector<float>{-.1f, 0, 0}));
  Map::KNNHeapType heap;
  map.getTopK({bad, 0, 0}, heap);
  map.getTopK_VN({huge, 0, 0}, heap);
  EXPECT_EQ(heap.count, 0);
  EXPECT_THROW(map.SetOptions({0.f, 10}), std::invalid_argument);
  EXPECT_THROW(map.SetOptions({.5f, 0}), std::invalid_argument);
  EXPECT_THROW(map.SetOptions({.2f, 10}), std::logic_error);
  map.clear();
  EXPECT_NO_THROW(map.SetOptions({.2f, 10}));
}

TEST(OctVoxMap, HeapRespectsTemplateSize) {
  LI2Sup::KNNHeap<3, Eigen::Vector3f> heap;
  for (float x : {5.f, 4.f, 3.f, 2.f, 1.f}) heap.try_insert(x*x, {x, 0, 0});
  EXPECT_EQ(heap.count, 3);
  EXPECT_EQ(heap.max_dist2(), 9.f);

  LI2Sup::KNNHeap<6, Eigen::Vector3f> larger;
  for (float x : {7.f, 1.f, 2.f, 3.f, 4.f, 6.f, 5.f}) larger.try_insert(x*x, {x, 0, 0});
  EXPECT_EQ(larger.count, 6);
  EXPECT_EQ(larger.max_dist2(), 36.f);
}

void check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

TEST(AdaptivePlane, Expansion) {
  Map map;
  Plane plane{};
  const Eigen::Vector3f query(.125f, .125f, .15f);
  Map::Points row;
  for (int i = -2; i <= 2; ++i) row.emplace_back(.125f + .25f * i, .125f, .125f);
  map.insert(row);
  check(!map.fitAdaptivePlane(query, .05, plane), "a single scan line cannot define a plane");

  // Nearly parallel returns lie on opposite sides of a subvoxel boundary.
  // A permissive spread threshold accepts this strip. The default must reject it.
  Map strip;
  for (auto& p : row) p.y() = .24f;
  strip.insert(row);
  for (auto& p : row) p.y() = .26f;
  strip.insert(row);
  check(strip.fitAdaptivePlane(query, .001, plane), "spread threshold ignored");
  check(!strip.fitAdaptivePlane(query, .05, plane), "narrow strip gave a spurious normal");

  // Two more rows lie outside the 3x3x3 neighbourhood. The larger scale is needed.
  for (float y : {-.375f, .625f}) {
    for (auto& p : row) p.y() = y;
    map.insert(row);
    strip.insert(row);
  }
  check(strip.fitAdaptivePlane(query, .05, plane), "narrow support prevented expansion");
  check(map.fitAdaptivePlane(query, .05, plane), "failed to expand planar support");
  check(std::abs(std::abs(plane[2]) - 1.) < 1e-8 &&
            std::abs(.125 * plane[2] + plane[3]) < 1e-8,
        "expanded plane has incorrect normal or offset");
  check(!map.fitAdaptivePlane(query, -1., plane), "invalid spread ratio accepted");
  check(!map.fitAdaptivePlane({0, 0, std::numeric_limits<float>::quiet_NaN()}, .05, plane),
        "non-finite query accepted");
}

TEST(AdaptivePlane, LocalFit) {
  Map map;
  Map::Points points;
  for (int i = -1; i <= 1; ++i)
    for (int j = -1; j <= 1; ++j)
      points.emplace_back(.125f + i * .25f, .125f + j * .25f, .125f + i * .25f);
  // Off-plane clutter in the next neighbourhood must not bias the local fit.
  points.emplace_back(-.375f, .125f, .625f);
  points.emplace_back(.625f, .125f, -.375f);
  map.insert(points);
  const Map& shared = map;
  tbb::parallel_for(0, 128, [&](int i) {
    const Eigen::Vector3f query(.125f, .125f, .12f + i * .0001f);
    Map::KNNHeapType nearest;
    shared.getTopK(query, nearest);
    check(nearest.count == 5, "parallel nearest-neighbour query lost points");
    Plane plane{};
    check(shared.fitAdaptivePlane(query, .05, plane), "plane through the origin lost");
    const Eigen::Vector3d n(plane[0], plane[1], plane[2]);
    check(std::abs(n.norm() - 1.) < 1e-8 && std::abs(n.x() + n.z()) < 1e-8 &&
              std::abs(n.y()) < 1e-8 && std::abs(plane[3]) < 1e-8,
          "local plane biased by unrelated returns");
  });
}

TEST(AdaptivePlane, Rejection) {
  Map map;
  Plane plane{};
  const Eigen::Vector3f query = Eigen::Vector3f::Constant(.125f);
  check(!map.fitAdaptivePlane(query, .05, plane), "empty map accepted");
  Map::Points cube;
  for (int i = 0; i < 8; ++i)
    cube.emplace_back((i & 1) * .25f, ((i >> 1) & 1) * .25f, ((i >> 2) & 1) * .25f);
  map.insert(cube);
  check(!map.fitAdaptivePlane(query, .05, plane), "isotropic cloud accepted");
}
}  // namespace
