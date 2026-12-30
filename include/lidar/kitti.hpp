#pragma once
#include <filesystem>
#include <vector>

#include "lidar/types.hpp"

namespace lidar {

// Reads one KITTI scan: a list of 32-bit floats, four per point.
Cloud read_scan(const std::filesystem::path& file);

// All scans of one drive in time order. `drive` is the folder that ends in "_sync".
// The file name is the frame number. Some numbers are missing, so never count instead.
std::vector<std::filesystem::path> list_scans(const std::filesystem::path& drive);

}  // namespace lidar
