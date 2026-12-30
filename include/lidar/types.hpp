#pragma once
#include <vector>

namespace lidar {

// One LiDAR return, in metres from the sensor: x forward, y left, z up.
struct Point {
  float x, y, z, reflectance;
};
using Cloud = std::vector<Point>;

// x, y, z is the centre. yaw is the rotation around z in radians; 0 means length points along x.
struct Box {
  float x = 0, y = 0, z = 0;
  float length = 0, width = 0, height = 0;
  float yaw = 0;
};

struct Detection {
  Box box;
  int points = 0;  // how many LiDAR points it was made from
};

}  // namespace lidar
