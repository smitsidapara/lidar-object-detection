// Finds objects in each incoming scan and publishes them as boxes for RViz.
#include <chrono>
#include <cmath>
#include <exception>
#include <memory>
#include <stdexcept>
#include <vector>

#include <geometry_msgs/msg/point.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include "lidar/detector.hpp"

class DetectorNode : public rclcpp::Node {
 public:
  DetectorNode() : Node("lidar_detector") {
    // Read once at the start. Change one with: ros2 run ... --ros-args -p group_distance:=0.5
    if (declare_parameter<bool>("baseline", false)) settings_ = lidar::Settings::baseline();
    settings_.ground_margin = static_cast<float>(declare_parameter<double>("ground_margin", settings_.ground_margin));
    settings_.group_distance = static_cast<float>(declare_parameter<double>("group_distance", settings_.group_distance));
    settings_.ransac_rounds = static_cast<int>(declare_parameter<int>("ransac_rounds", settings_.ransac_rounds));
    settings_.min_points = static_cast<int>(declare_parameter<int>("min_points", settings_.min_points));
    if (settings_.group_distance <= 0) throw std::runtime_error("'group_distance' must be above 0");

    publisher_ = create_publisher<visualization_msgs::msg::MarkerArray>("objects", 5);
    // Keep only the newest scan: an old result is useless while driving.
    subscription_ = create_subscription<sensor_msgs::msg::PointCloud2>(
        "points", 1, [this](sensor_msgs::msg::PointCloud2::ConstSharedPtr message) { on_scan(*message); });
  }

 private:
  void on_scan(const sensor_msgs::msg::PointCloud2& message) {
    const auto start = std::chrono::steady_clock::now();
    lidar::Cloud cloud;
    cloud.reserve(message.width * message.height);
    sensor_msgs::PointCloud2ConstIterator<float> x(message, "x"), y(message, "y"), z(message, "z"),
        reflectance(message, "intensity");
    for (; x != x.end(); ++x, ++y, ++z, ++reflectance) cloud.push_back({*x, *y, *z, *reflectance});

    const auto detections = lidar::detect(cloud, settings_);
    publish(message.header, detections);

    const std::chrono::duration<double, std::milli> time = std::chrono::steady_clock::now() - start;
    RCLCPP_INFO_THROTTLE(get_logger(), *get_clock(), 2000, "%zu points, %zu objects, %.1f ms",
                         cloud.size(), detections.size(), time.count());
  }

  // The 12 edges of a box. Corners are numbered 0 to 7, one bit per axis,
  // so two corners share an edge when exactly one bit differs.
  static void add_edges(const lidar::Box& box, std::vector<geometry_msgs::msg::Point>& lines) {
    const auto corner = [&box](int number) {
      const float along = (number & 1 ? 0.5f : -0.5f) * box.length;
      const float across = (number & 2 ? 0.5f : -0.5f) * box.width;
      geometry_msgs::msg::Point p;
      p.x = box.x + along * std::cos(box.yaw) - across * std::sin(box.yaw);
      p.y = box.y + along * std::sin(box.yaw) + across * std::cos(box.yaw);
      p.z = box.z + (number & 4 ? 0.5f : -0.5f) * box.height;
      return p;
    };
    for (int from = 0; from < 8; ++from) {
      for (const int bit : {1, 2, 4}) {
        if (from & bit) continue;
        lines.push_back(corner(from));
        lines.push_back(corner(from | bit));
      }
    }
  }

  void publish(const std_msgs::msg::Header& header, const std::vector<lidar::Detection>& detections) {
    visualization_msgs::msg::MarkerArray markers;
    visualization_msgs::msg::Marker marker;
    marker.header = header;
    marker.ns = "objects";
    marker.action = visualization_msgs::msg::Marker::DELETEALL;  // remove the last scan's boxes
    markers.markers.push_back(marker);

    marker.action = visualization_msgs::msg::Marker::ADD;
    marker.type = visualization_msgs::msg::Marker::LINE_LIST;  // every two points are one line
    marker.id = 1;
    marker.scale.x = 0.08;  // line width in metres
    marker.color.r = 1.0f;
    marker.color.g = 0.2f;
    marker.color.b = 0.9f;
    marker.color.a = 1.0f;
    for (const auto& detection : detections) add_edges(detection.box, marker.points);
    if (!marker.points.empty()) markers.markers.push_back(marker);
    publisher_->publish(markers);
  }

  lidar::Settings settings_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr publisher_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr subscription_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<DetectorNode>());
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("lidar_detector"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
