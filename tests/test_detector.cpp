// Checks the detector on small made-up scenes where the right answer is known.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <map>
#include <numeric>
#include <random>

#include "lidar/detector.hpp"
#include "lidar/kitti.hpp"

using lidar::Cloud;

namespace {

constexpr float kRoad = -1.73f;

Cloud flat_road() {
  Cloud cloud;
  for (float x = -20; x <= 40; x += 0.5f) {
    for (float y = -10; y <= 10; y += 0.5f) cloud.push_back({x, y, kRoad, 0});
  }
  return cloud;
}

// A solid block of points standing on the road.
void add_block(Cloud& cloud, float x, float y, float length, float width, float height) {
  constexpr int kSteps = 12;
  for (int i = 0; i <= kSteps; ++i) {
    for (int j = 0; j <= kSteps; ++j) {
      for (int k = 0; k <= kSteps; ++k) {
        cloud.push_back({x + length * (float(i) / kSteps - 0.5f), y + width * (float(j) / kSteps - 0.5f),
                         kRoad + height * float(k) / kSteps, 0});
      }
    }
  }
}

// The number of different groups.
int count_groups(const Cloud& cloud, const lidar::Settings& settings) {
  const auto groups = lidar::group_points(cloud, settings);
  return *std::max_element(groups.begin(), groups.end()) + 1;
}

const lidar::Settings kBaseline = lidar::Settings::baseline();

}  // namespace

TEST(Ground, FlatRoadIsAllGround) {
  for (const bool is_ground : lidar::find_ground(flat_road())) EXPECT_TRUE(is_ground);
}

TEST(Ground, RoofOfACarIsNotGround) {
  Cloud cloud = flat_road();
  cloud.push_back({10, 2, kRoad + 1.5f, 0});
  EXPECT_FALSE(lidar::find_ground(cloud).back());
}

TEST(Ground, RansacHandlesSlopedRoad) {
  Cloud cloud;
  for (float x = -20; x <= 40; x += 0.5f) {
    for (float y = -10; y <= 10; y += 0.5f) {
      cloud.push_back({x, y, kRoad + 0.03f * x, 0});
    }
  }

  const auto baseline = lidar::find_ground(cloud, kBaseline);
  EXPECT_FALSE(std::all_of(baseline.begin(), baseline.end(), [](bool value) { return value; }));

  for (const bool is_ground : lidar::find_ground(cloud)) {
    EXPECT_TRUE(is_ground);
  }
}

TEST(Ground, RansacIsNotFooledByAWall) {
  Cloud cloud = flat_road();  // 4961 points
  for (float x = 0; x < 40; x += 0.2f) {
    for (float z = kRoad; z < 5; z += 0.1f) cloud.push_back({x, 8, z, 0});  // more points than the road
  }
  const auto ground = lidar::find_ground(cloud);
  EXPECT_TRUE(ground.front());
  EXPECT_FALSE(ground.back());
}

TEST(Ground, TooFewPointsDoNotCrash) {
  EXPECT_TRUE(lidar::find_ground({}).empty());
  EXPECT_EQ(lidar::find_ground({{5, 0, kRoad, 0}, {5, 0, 0, 0}}), (std::vector<bool>{true, false}));
}

TEST(Groups, CarAcrossABorderIsOneObject) {
  Cloud car;
  add_block(car, 12, 4, 4, 1.8f, 1.5f);  // x = 12 and y = 4 are borders of the 4 m squares
  EXPECT_EQ(count_groups(car, kBaseline), 4);
  EXPECT_EQ(count_groups(car, {}), 1);
}

TEST(Groups, TwoPeopleCloseTogetherAreTwoObjects) {
  Cloud people;
  add_block(people, 9, 1, 0.5f, 0.5f, 1.8f);
  add_block(people, 9, 2.5f, 0.5f, 0.5f, 1.8f);
  EXPECT_EQ(count_groups(people, kBaseline), 1);
  EXPECT_EQ(count_groups(people, {}), 2);
}

TEST(Groups, MatchesComparingAllPoints) {
  std::mt19937 random(1);
  std::uniform_real_distribution<float> position(-4, 4);
  Cloud cloud;
  for (int i = 0; i < 1500; ++i) cloud.push_back({position(random), position(random), position(random), 0});
  const auto groups = lidar::group_points(cloud);

  // The slow way: join the numbers of every close pair until nothing changes.
  std::vector<int> expected(cloud.size());
  std::iota(expected.begin(), expected.end(), 0);
  const float distance = lidar::Settings{}.group_distance;
  for (bool changed = true; changed;) {
    changed = false;
    for (std::size_t i = 0; i < cloud.size(); ++i) {
      for (std::size_t j = 0; j < cloud.size(); ++j) {
        const float dx = cloud[i].x - cloud[j].x, dy = cloud[i].y - cloud[j].y, dz = cloud[i].z - cloud[j].z;
        if (dx * dx + dy * dy + dz * dz < distance * distance && expected[j] < expected[i]) {
          expected[i] = expected[j];
          changed = true;
        }
      }
    }
  }
  std::map<int, int> partner;  // the two ways may number the groups differently
  for (std::size_t i = 0; i < cloud.size(); ++i) {
    EXPECT_EQ(partner.try_emplace(expected[i], groups[i]).first->second, groups[i]);
  }
  EXPECT_EQ(static_cast<int>(partner.size()), count_groups(cloud, {}));
  EXPECT_GT(partner.size(), 1u);
}

TEST(Box, TurnsWithTheCar) {
  // Only the two sides that the LiDAR can see, turned by 30 degrees.
  constexpr float kYaw = 0.5236f;
  Cloud car;
  const auto add = [&car](float along, float across) {
    for (float z = -1.5f; z < 0; z += 0.3f) {
      car.push_back({15 + along * std::cos(kYaw) - across * std::sin(kYaw),
                     3 + along * std::sin(kYaw) + across * std::cos(kYaw), z, 0});
    }
  };
  for (float along = -2; along <= 2; along += 0.1f) add(along, -0.9f);
  for (float across = -0.9f; across <= 0.9f; across += 0.1f) add(-2, across);

  const lidar::Box box = lidar::fit_box(car);
  EXPECT_NEAR(box.yaw, kYaw, 0.04);
  EXPECT_NEAR(box.length, 4, 0.15);
  EXPECT_NEAR(box.width, 1.8, 0.15);
  EXPECT_NEAR(box.x, 15, 0.1);
  EXPECT_NEAR(box.y, 3, 0.1);
  // Without turning, the box covers more ground than the 7.2 square metres of the car.
  const lidar::Box straight = lidar::fit_box(car, lidar::BoxMethod::Baseline);
  EXPECT_GT(straight.length * straight.width, 8.0f);
}

TEST(Box, SurroundsThePoints) {
  Cloud block;
  add_block(block, 10, 2, 4, 2, 1.5f);
  const lidar::Box box = lidar::fit_box(block);
  EXPECT_NEAR(box.x, 10, 0.01);
  EXPECT_NEAR(box.y, 2, 0.01);
  EXPECT_NEAR(box.length, 4, 0.01);
  EXPECT_NEAR(box.width, 2, 0.01);
  EXPECT_NEAR(box.height, 1.5, 0.01);
}

TEST(Detect, EmptyScanAndEmptyRoadGiveNothing) {
  EXPECT_TRUE(lidar::detect({}).empty());
  EXPECT_TRUE(lidar::detect(flat_road()).empty());
}

TEST(Detect, FindsTwoSeparateCars) {
  Cloud cloud = flat_road();
  add_block(cloud, 10, 2, 3.8f, 1.8f, 1.5f);
  add_block(cloud, 22, -6, 3.8f, 1.8f, 1.5f);
  const auto objects = lidar::detect(cloud);
  ASSERT_EQ(objects.size(), 2u);
  EXPECT_NEAR(objects[0].box.x, 10, 0.2);
  EXPECT_NEAR(objects[1].box.x, 22, 0.2);
}

TEST(Detect, IgnoresAFewStrayPoints) {
  Cloud cloud = flat_road();
  for (int i = 0; i < 5; ++i) cloud.push_back({10, 2, float(i) * 0.2f, 0});
  EXPECT_TRUE(lidar::detect(cloud).empty());
}

TEST(Kitti, ReadsAScanAndRejectsABrokenOne) {
  const auto file = std::filesystem::temp_directory_path() / "lidar_test_scan.bin";
  const float values[] = {1, 2, 3, 0.5f, 4, 5, 6, 0.25f};
  std::ofstream(file, std::ios::binary).write(reinterpret_cast<const char*>(values), sizeof(values));
  const Cloud cloud = lidar::read_scan(file);
  ASSERT_EQ(cloud.size(), 2u);
  EXPECT_EQ(cloud[1].x, 4);
  EXPECT_EQ(cloud[1].reflectance, 0.25f);

  std::filesystem::resize_file(file, 10);
  EXPECT_THROW(lidar::read_scan(file), std::runtime_error);
  std::filesystem::remove(file);
  EXPECT_THROW(lidar::list_scans("/no/such/drive"), std::runtime_error);
}
