#pragma once
#include <vector>

#include "lidar/types.hpp"

namespace lidar {

// Baseline: fixed height. Ransac: fits a plane to the road.
enum class GroundMethod { Baseline, Ransac };
// Baseline: fixed 4 x 4 m squares. Distance: points close to each other belong together.
enum class GroupMethod { Baseline, Distance };
// Baseline: never rotated. Rotated: turned to follow the sides of the object.
enum class BoxMethod { Baseline, Rotated };

// Everything that can be tuned. The default values are the final version.
struct Settings {
  GroundMethod ground = GroundMethod::Ransac;
  GroupMethod group = GroupMethod::Distance;
  BoxMethod box = BoxMethod::Rotated;

  float ground_margin = 0.3f;   // m, points lower than this above the road are ground
  int ransac_rounds = 100;      // planes to try
  float group_distance = 0.7f;  // m, points closer than this belong together

  // Groups outside these limits are not cars, people or cyclists.
  int min_points = 10;
  float min_height = 0.5f, max_height = 4.0f, max_length = 15.0f;

  // The simple first version, kept to compare with.
  static Settings baseline() {
    Settings settings;
    settings.ground = GroundMethod::Baseline;
    settings.group = GroupMethod::Baseline;
    settings.box = BoxMethod::Baseline;
    return settings;
  }
};

// Step 1: true for every point that belongs to the ground.
std::vector<bool> find_ground(const Cloud& cloud, const Settings& settings = {});

// Step 2: a group number for every point, counting from 0.
std::vector<int> group_points(const Cloud& cloud, const Settings& settings = {});

// Step 3: a box around some points. `points` must not be empty.
Box fit_box(const Cloud& points, BoxMethod method = BoxMethod::Rotated);

// All steps together: points in, objects out.
std::vector<Detection> detect(const Cloud& cloud, const Settings& settings = {});

}  // namespace lidar
