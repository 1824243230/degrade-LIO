#include <pcl/point_types.h>

#include <gtest/gtest.h>
#include <limits>
#include <stdexcept>

#include "super_lio/mapping/VoxelGridFilter.h"

namespace {
using Point = pcl::PointXYZI;
using Cloud = pcl::PointCloud<Point>;

Point point(float x, float y, float z, float intensity) {
  Point p;
  p.x = x;
  p.y = y;
  p.z = z;
  p.intensity = intensity;
  return p;
}

void check(bool ok, const char* message) {
  if (!ok) throw std::runtime_error(message);
}

TEST(ScanVoxel, ModeSwitch) {
  Cloud::Ptr scan(new Cloud), out(new Cloud);
  scan->header.stamp = 517;
  scan->push_back(point(1.75f, .25f, .75f, 14));
  scan->push_back(point(.875f, .875f, .875f, 21));
  LI2Sup::VoxelGridClosest<Point> filter;
  filter.setInputCloud(scan);
  filter.setLeafSize(2);
  filter.filter(out);
  check(out->size() == 2, "default grid must remain centred on the origin");
  filter.setPclAlignedClosest(true);
  filter.filter(out);
  check(out->size() == 1 && (*out)[0].x == .875f && (*out)[0].intensity == 21,
        "PCL-aligned grid must select the nearest measured return");
  check(out->header.stamp == scan->header.stamp, "lost scan header");
  filter.setPclAlignedClosest(false);
  filter.filter(out);
  check(out->size() == 2, "failed to restore original grid");
}

TEST(ScanVoxel, OriginGridRetainsDistantCellsInInputOrder) {
  Cloud::Ptr scan(new Cloud), out(new Cloud);
  scan->push_back(point(-500.6f, 1, 0, 1));
  scan->push_back(point(-500.5f, 0, 0, 2));
  scan->push_back(point(-500.5f, 1, 0, 3));
  scan->push_back(point(-500.5f, 1, 0, 4));
  scan->push_back(point(std::numeric_limits<float>::quiet_NaN(), 0, 0, 5));
  LI2Sup::VoxelGridClosest<Point> filter;
  filter.setInputCloud(scan);
  filter.filter(out);
  ASSERT_EQ(out->size(), 2u);
  EXPECT_EQ((*out)[0].intensity, 3);
  EXPECT_EQ((*out)[1].intensity, 2);
  scan->push_back(point(std::numeric_limits<float>::max(), 0, 0, 6));
  EXPECT_THROW(filter.filter(out), std::overflow_error);
}

TEST(ScanVoxel, BoundariesAndTies) {
  Cloud::Ptr scan(new Cloud), out(new Cloud);
  scan->push_back(point(-1.25f, -.625f, -2.25f, 11));
  scan->push_back(point(-1.25f, -.875f, -2.25f, 12));
  scan->push_back(point(-1.25f, -1, -2.25f, 13));
  scan->push_back(point(-1.25f, -.5f, -2.25f, 14));
  scan->push_back(point(-1.25f, -.75f, -2, 15));
  scan->push_back(point(-1.75f, -.75f, -2.25f, 10));
  LI2Sup::VoxelGridClosest<Point> filter;
  filter.setInputCloud(scan);
  filter.setLeafSize(.5f);
  filter.setPclAlignedClosest(true);
  filter.filter(out);
  check(out->size() == 4, "negative voxels must use floor");
  const float expected[] = {10, 11, 14, 15};
  for (int i = 0; i < 4; ++i)
    check((*out)[i].intensity == expected[i], "incorrect cell order or representative");
  std::swap((*scan)[0], (*scan)[1]);
  filter.filter(out);
  check(out->size() == 4 && (*out)[1].intensity == 12, "ties must keep the first input");
}

TEST(ScanVoxel, InvalidAndWideScan) {
  Cloud::Ptr scan(new Cloud), out(new Cloud);
  LI2Sup::VoxelGridClosest<Point> filter;
  for (float size : {0.f, -1.f, std::numeric_limits<float>::infinity()}) {
    try {
      filter.setLeafSize(size);
    } catch (const std::invalid_argument&) {
      continue;
    }
    throw std::runtime_error("invalid leaf size accepted");
  }
  filter.setInputCloud(scan);
  filter.setLeafSize(.125f);
  filter.setPclAlignedClosest(true);
  scan->push_back(point(std::numeric_limits<float>::quiet_NaN(), 0, 0, 1));
  scan->push_back(point(0, 0, std::numeric_limits<float>::infinity(), 2));
  filter.filter(out);
  check(out->empty() && out->is_dense && out->width == 0 && out->height == 1,
        "invalid returns must be ignored");
  scan->push_back(point(-1e9f, 3, 4, 3));
  scan->push_back(point(-1e9f, 0, 4, 4));
  filter.filter(out);
  check(out->size() == 2 && (*out)[0].intensity == 4 && (*out)[1].intensity == 3,
        "large signed cell indices must stay distinct");
  scan->push_back(point(std::numeric_limits<float>::max(), 0, 0, 5));
  try {
    filter.filter(out);
  } catch (const std::overflow_error&) {
    return;
  }
  throw std::runtime_error("missing voxel index overflow check");
}
}  // namespace
