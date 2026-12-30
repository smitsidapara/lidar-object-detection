#include "lidar/kitti.hpp"

#include <algorithm>
#include <fstream>
#include <stdexcept>

namespace lidar {

Cloud read_scan(const std::filesystem::path& file) {
  static_assert(sizeof(Point) == 4 * sizeof(float), "Point must match the file layout");
  std::ifstream in(file, std::ios::binary);
  if (!in) throw std::runtime_error("Could not open " + file.string());
  const auto bytes = std::filesystem::file_size(file);
  if (bytes % sizeof(Point) != 0) throw std::runtime_error("Not a KITTI scan: " + file.string());
  Cloud cloud(bytes / sizeof(Point));
  if (!in.read(reinterpret_cast<char*>(cloud.data()), static_cast<std::streamsize>(bytes))) {
    throw std::runtime_error("Could not read " + file.string());
  }
  return cloud;
}

std::vector<std::filesystem::path> list_scans(const std::filesystem::path& drive) {
  const auto folder = drive / "velodyne_points" / "data";
  std::vector<std::filesystem::path> scans;
  if (std::filesystem::is_directory(folder)) {
    for (const auto& entry : std::filesystem::directory_iterator(folder)) {
      if (entry.path().extension() == ".bin") scans.push_back(entry.path());
    }
  }
  if (scans.empty()) {
    throw std::runtime_error("No scans in " + folder.string() +
                             ". The drive folder must end in '_sync'.");
  }
  std::sort(scans.begin(), scans.end());
  return scans;
}

}  // namespace lidar
