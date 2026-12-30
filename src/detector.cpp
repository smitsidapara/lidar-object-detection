#include "lidar/detector.hpp"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdint>
#include <random>
#include <unordered_map>

namespace lidar {
namespace {

constexpr float kSensorHeight = 1.73f;  // m, KITTI's LiDAR above the road
constexpr float kPi = 3.14159265f;

// ---------- Step 1: ground ----------

// The road as z = slope_x * x + slope_y * y + height.
struct Plane {
  float slope_x = 0, slope_y = 0, height = -kSensorHeight;
  // Vertical distance. For a nearly flat plane this is almost the same as the shortest distance.
  float above(const Point& p) const { return p.z - (slope_x * p.x + slope_y * p.y + height); }
};

// The plane through three points. Returns false if it cannot be a road.
bool plane_through(const Point& a, const Point& b, const Point& c, Plane& plane) {
  constexpr float kMaxSlope = 0.176f;        // tan(10 degrees)
  constexpr float kMaxHeightError = 0.3f;    // m, the car moves a little on its springs

  // The cross product of two sides is the normal: it stands at a right angle on the plane.
  const float ux = b.x - a.x, uy = b.y - a.y, uz = b.z - a.z;
  const float vx = c.x - a.x, vy = c.y - a.y, vz = c.z - a.z;
  const float nx = uy * vz - uz * vy;
  const float ny = uz * vx - ux * vz;
  const float nz = ux * vy - uy * vx;
  if (std::abs(nz) < 1e-3f) return false;  // a vertical plane, or three points on one line

  plane.slope_x = -nx / nz;
  plane.slope_y = -ny / nz;
  plane.height = a.z - plane.slope_x * a.x - plane.slope_y * a.y;
  return std::hypot(plane.slope_x, plane.slope_y) < kMaxSlope &&
         std::abs(plane.height + kSensorHeight) < kMaxHeightError;
}

// RANSAC: guess many planes from three random points each, keep the one with the most points on it.
// If no guess can be a road, the result is a flat road at the usual height.
Plane find_road(const Cloud& cloud, int rounds) {
  constexpr float kOnPlane = 0.15f;         // m
  constexpr std::size_t kMaxVoters = 8000;  // enough to compare planes, and much faster than all points

  Plane best;
  if (cloud.size() < 3) return best;
  Cloud voters;
  const std::size_t step = cloud.size() / kMaxVoters + 1;
  for (std::size_t i = 0; i < cloud.size(); i += step) voters.push_back(cloud[i]);

  std::mt19937 random(42);  // fixed seed: the same scan always gives the same result
  std::uniform_int_distribution<std::size_t> pick(0, cloud.size() - 1);
  int most_votes = 0;
  for (int round = 0; round < rounds; ++round) {
    Plane plane;
    if (!plane_through(cloud[pick(random)], cloud[pick(random)], cloud[pick(random)], plane)) continue;
    int votes = 0;
    for (const Point& p : voters) votes += std::abs(plane.above(p)) < kOnPlane;
    if (votes > most_votes) {
      most_votes = votes;
      best = plane;
    }
  }
  return best;
}

// ---------- Step 2: groups ----------

// BASELINE: cuts the world into fixed 4 x 4 m squares, one group per square.
// Fails when an object crosses a border, or when two objects share a square.
std::vector<int> group_by_square(const Cloud& cloud) {
  constexpr float kCell = 4.0f;
  std::unordered_map<std::int64_t, int> group_of_cell;
  std::vector<int> groups(cloud.size());
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    const auto cx = static_cast<std::int64_t>(std::floor(cloud[i].x / kCell));
    const auto cy = static_cast<std::int64_t>(std::floor(cloud[i].y / kCell));
    const auto next = static_cast<int>(group_of_cell.size());
    groups[i] = group_of_cell.try_emplace(cx * 100000 + cy, next).first->second;
  }
  return groups;
}

// A cube of the voxel grid, as wide as the grouping distance.
struct Voxel {
  int x, y, z;
  std::vector<int> waiting;     // points that have no group yet
  std::array<int, 27> near;     // this voxel and the 26 around it, -1 where there are no points
  bool near_known = false;
};

// Puts three voxel numbers into one 64-bit key, 21 bits each.
std::int64_t voxel_key(int x, int y, int z) {
  constexpr std::int64_t kOffset = 1 << 20;  // makes negative numbers positive
  return ((x + kOffset) << 42) | ((y + kOffset) << 21) | (z + kOffset);
}

// Points closer than `distance` belong together, and so do their neighbours, and so on.
// A voxel is as wide as `distance`, so all neighbours of a point are in the 27 voxels around it.
std::vector<int> group_by_distance(const Cloud& cloud, float distance) {
  std::unordered_map<std::int64_t, int> voxel_of_key;
  voxel_of_key.reserve(cloud.size());
  std::vector<Voxel> voxels;
  std::vector<int> voxel_of_point(cloud.size());
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    const int x = static_cast<int>(std::floor(cloud[i].x / distance));
    const int y = static_cast<int>(std::floor(cloud[i].y / distance));
    const int z = static_cast<int>(std::floor(cloud[i].z / distance));
    const auto [entry, is_new] = voxel_of_key.try_emplace(voxel_key(x, y, z), static_cast<int>(voxels.size()));
    if (is_new) voxels.push_back({x, y, z, {}, {}, false});
    voxels[entry->second].waiting.push_back(static_cast<int>(i));
    voxel_of_point[i] = entry->second;
  }

  std::vector<int> groups(cloud.size(), -1);
  std::vector<int> to_visit;
  int group = 0;
  for (std::size_t start = 0; start < cloud.size(); ++start) {
    if (groups[start] >= 0) continue;
    // Start a new group here and let it grow until no point is close enough any more.
    groups[start] = group;
    to_visit.push_back(static_cast<int>(start));
    while (!to_visit.empty()) {
      const int current = to_visit.back();
      to_visit.pop_back();
      const Point& p = cloud[current];

      Voxel& home = voxels[voxel_of_point[current]];
      if (!home.near_known) {  // look the neighbours up once per voxel, not once per point
        home.near_known = true;
        int n = 0;
        for (int dx = -1; dx <= 1; ++dx) {
          for (int dy = -1; dy <= 1; ++dy) {
            for (int dz = -1; dz <= 1; ++dz) {
              const auto found = voxel_of_key.find(voxel_key(home.x + dx, home.y + dy, home.z + dz));
              home.near[n++] = found == voxel_of_key.end() ? -1 : found->second;
            }
          }
        }
      }

      for (const int near : home.near) {
        if (near < 0) continue;
        std::vector<int>& waiting = voxels[near].waiting;
        for (std::size_t w = 0; w < waiting.size();) {
          const int other = waiting[w];
          const Point& q = cloud[other];
          const float dx = p.x - q.x, dy = p.y - q.y, dz = p.z - q.z;
          if (dx * dx + dy * dy + dz * dz >= distance * distance) {
            ++w;
            continue;
          }
          if (groups[other] < 0) {
            groups[other] = group;
            to_visit.push_back(other);
          }
          waiting[w] = waiting.back();  // it has a group now, so never look at it again
          waiting.pop_back();
        }
      }
    }
    ++group;
  }
  return groups;
}

// ---------- Step 3: boxes ----------

// The box around the points for one given direction.
Box box_at_angle(const Cloud& points, float yaw) {
  const float c = std::cos(yaw), s = std::sin(yaw);
  float low_a = 1e9f, high_a = -1e9f, low_b = 1e9f, high_b = -1e9f, low_z = 1e9f, high_z = -1e9f;
  for (const Point& p : points) {
    const float a = c * p.x + s * p.y;   // position along the box
    const float b = -s * p.x + c * p.y;  // position across the box
    low_a = std::min(low_a, a), high_a = std::max(high_a, a);
    low_b = std::min(low_b, b), high_b = std::max(high_b, b);
    low_z = std::min(low_z, p.z), high_z = std::max(high_z, p.z);
  }
  const float a = (low_a + high_a) / 2, b = (low_b + high_b) / 2;
  Box box;
  box.x = c * a - s * b;  // turn the centre back
  box.y = s * a + c * b;
  box.z = (low_z + high_z) / 2;
  box.length = high_a - low_a;
  box.width = high_b - low_b;
  box.height = high_z - low_z;
  box.yaw = yaw;
  return box;
}

// How far the points are from the nearest side of the box, on average.
// LiDAR sees the outside of a car, so in the right direction most points lie on a side.
float distance_to_sides(const Cloud& points, const Box& box) {
  const float c = std::cos(box.yaw), s = std::sin(box.yaw);
  float sum = 0;
  for (const Point& p : points) {
    const float dx = p.x - box.x, dy = p.y - box.y;
    const float to_end = box.length / 2 - std::abs(c * dx + s * dy);
    const float to_side = box.width / 2 - std::abs(-s * dx + c * dy);
    sum += std::min(to_end, to_side);
  }
  return sum / static_cast<float>(points.size());
}

}  // namespace

std::vector<bool> find_ground(const Cloud& cloud, const Settings& settings) {
  // BASELINE: assumes a perfectly flat road, exactly 1.73 m below the sensor.
  // Fails on slopes, and when the car tips forward while braking.
  Plane road;
  if (settings.ground == GroundMethod::Ransac) road = find_road(cloud, settings.ransac_rounds);
  std::vector<bool> ground(cloud.size());
  for (std::size_t i = 0; i < cloud.size(); ++i) ground[i] = road.above(cloud[i]) < settings.ground_margin;
  return ground;
}

std::vector<int> group_points(const Cloud& cloud, const Settings& settings) {
  if (settings.group == GroupMethod::Baseline) return group_by_square(cloud);
  return group_by_distance(cloud, settings.group_distance);
}

Box fit_box(const Cloud& points, BoxMethod method) {
  if (method == BoxMethod::Baseline) return box_at_angle(points, 0);

  // Try every direction from 0 to 90 degrees. After that the same boxes come again.
  constexpr int kStepDegrees = 2;
  constexpr std::size_t kMaxPoints = 500;  // enough to compare directions
  const std::size_t step = points.size() / kMaxPoints + 1;
  Cloud sample;
  for (std::size_t i = 0; i < points.size(); i += step) sample.push_back(points[i]);

  float best_yaw = 0, best_distance = 1e9f;
  for (int degrees = 0; degrees < 90; degrees += kStepDegrees) {
    const float yaw = static_cast<float>(degrees) * kPi / 180;
    const float distance = distance_to_sides(sample, box_at_angle(sample, yaw));
    if (distance < best_distance) {
      best_distance = distance;
      best_yaw = yaw;
    }
  }
  Box box = box_at_angle(points, best_yaw);
  if (box.width > box.length) {  // length is always the longer side
    std::swap(box.length, box.width);
    box.yaw += kPi / 2;
  }
  return box;
}

std::vector<Detection> detect(const Cloud& cloud, const Settings& settings) {
  const std::vector<bool> ground = find_ground(cloud, settings);
  Cloud rest;
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    if (!ground[i]) rest.push_back(cloud[i]);
  }

  const std::vector<int> groups = group_points(rest, settings);
  std::vector<Cloud> objects;
  for (std::size_t i = 0; i < rest.size(); ++i) {
    const auto group = static_cast<std::size_t>(groups[i]);
    if (group >= objects.size()) objects.resize(group + 1);
    objects[group].push_back(rest[i]);
  }

  std::vector<Detection> detections;
  for (const Cloud& points : objects) {
    if (points.size() < static_cast<std::size_t>(settings.min_points)) continue;
    const Box box = fit_box(points, settings.box);
    if (box.height < settings.min_height || box.height > settings.max_height) continue;
    if (std::max(box.length, box.width) > settings.max_length) continue;
    detections.push_back({box, static_cast<int>(points.size())});
  }
  return detections;
}

}  // namespace lidar
