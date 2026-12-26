#pragma once

#include <cstdlib>
#include <filesystem>
#include <stdexcept>
#include <unistd.h>
#include <pcl/io/pcd_io.h>

namespace LI2Sup {

// Write beside the destination so the final rename stays on one filesystem.
template <class Point>
void savePcdAtomic(const std::filesystem::path& path, const pcl::PointCloud<Point>& cloud) {
  if (cloud.empty()) throw std::runtime_error("Cannot save an empty map");
  if (path.has_parent_path()) std::filesystem::create_directories(path.parent_path());
  std::string tmp = path.string() + ".XXXXXX";
  const int fd = mkstemp(tmp.data());
  if (fd < 0) throw std::runtime_error("Cannot create temporary map beside " + path.string());
  close(fd);
  try {
    if (pcl::io::savePCDFileBinary(tmp, cloud) != 0)
      throw std::runtime_error("Failed to save map " + path.string());
    std::filesystem::rename(tmp, path);
  } catch (...) {
    std::error_code ignored;
    std::filesystem::remove(tmp, ignored);
    throw;
  }
}

}  // namespace LI2Sup
