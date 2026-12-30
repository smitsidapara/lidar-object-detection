// Finds objects in every scan of a drive and writes them to a CSV file. Needs no ROS.
//
//   detect_drive <drive folder ending in _sync> <output.csv> [options]
#include <algorithm>
#include <chrono>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <stdexcept>
#include <string>
#include <vector>

#include "lidar/detector.hpp"
#include "lidar/kitti.hpp"

// The group number of every point as 32-bit integers, -1 for ground. Only used to draw the demo.
void save_groups(const std::filesystem::path& file, const lidar::Cloud& cloud, const lidar::Settings& settings) {
  const auto ground = lidar::find_ground(cloud, settings);
  lidar::Cloud rest;
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    if (!ground[i]) rest.push_back(cloud[i]);
  }
  const auto groups = lidar::group_points(rest, settings);
  std::vector<std::int32_t> all(cloud.size(), -1);
  std::size_t next = 0;
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    if (!ground[i]) all[i] = groups[next++];
  }
  std::ofstream out(file, std::ios::binary);
  out.write(reinterpret_cast<const char*>(all.data()), static_cast<std::streamsize>(all.size() * sizeof(all[0])));
  if (!out) throw std::runtime_error("Could not write " + file.string());
}

int main(int argc, char** argv) {
  const char* usage =
      "Usage: detect_drive <drive folder ending in _sync> <output.csv>\n"
      "         [--baseline] [--flat-ground] [--group-distance METRES] [--ground-margin METRES]\n"
      "         [--save-groups FOLDER]\n";
  if (argc < 3) {
    std::cerr << usage;
    return 2;
  }
  try {
    lidar::Settings settings;
    std::filesystem::path groups_folder;
    for (int i = 3; i < argc; ++i) {
      const std::string option = argv[i];
      if (option == "--baseline") {
        settings = lidar::Settings::baseline();
      } else if (option == "--flat-ground") {  // the final version, but without RANSAC
        settings.ground = lidar::GroundMethod::Baseline;
      } else if (option == "--group-distance" && i + 1 < argc) {
        settings.group_distance = std::stof(argv[++i]);
      } else if (option == "--ground-margin" && i + 1 < argc) {
        settings.ground_margin = std::stof(argv[++i]);
      } else if (option == "--save-groups" && i + 1 < argc) {
        groups_folder = argv[++i];
        std::filesystem::create_directories(groups_folder);
      } else {
        std::cerr << usage;
        return 2;
      }
    }

    const auto scans = lidar::list_scans(argv[1]);
    std::ofstream out(argv[2]);
    if (!out) throw std::runtime_error(std::string("Could not write ") + argv[2]);
    out << "frame,x,y,z,length,width,height,yaw,points\n";

    std::vector<double> milliseconds;
    std::size_t objects = 0;
    for (const auto& file : scans) {
      const lidar::Cloud cloud = lidar::read_scan(file);  // reading is not part of the time

      const auto start = std::chrono::steady_clock::now();
      const auto detections = lidar::detect(cloud, settings);
      const std::chrono::duration<double, std::milli> time = std::chrono::steady_clock::now() - start;
      milliseconds.push_back(time.count());

      for (const auto& [box, points] : detections) {
        out << std::stoi(file.stem().string()) << ',' << box.x << ',' << box.y << ',' << box.z << ','
            << box.length << ',' << box.width << ',' << box.height << ',' << box.yaw << ',' << points << '\n';
      }
      objects += detections.size();
      if (!groups_folder.empty()) save_groups(groups_folder / file.filename(), cloud, settings);
    }

    std::sort(milliseconds.begin(), milliseconds.end());
    const auto n = milliseconds.size();
    std::cout << n << " scans, " << static_cast<double>(objects) / static_cast<double>(n) << " objects per scan\n"
              << "Time per scan: median " << milliseconds[n / 2] << " ms, 95% below "
              << milliseconds[n * 95 / 100] << " ms (the LiDAR gives a new scan every 100 ms)\n"
              << "Saved " << argv[2] << '\n';
  } catch (const std::exception& error) {
    std::cerr << "Error: " << error.what() << '\n';
    return 1;
  }
}
