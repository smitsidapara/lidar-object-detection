// Plays a KITTI drive as if it came from a live LiDAR.
#include <chrono>
#include <cstring>
#include <exception>
#include <filesystem>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "lidar/kitti.hpp"

class KittiPlayer : public rclcpp::Node {
 public:
  KittiPlayer() : Node("kitti_player") {
    scans_ = lidar::list_scans(declare_parameter<std::string>("drive", ""));
    const double rate = declare_parameter<double>("rate", 10.0);  // scans per second
    if (rate <= 0) throw std::runtime_error("'rate' must be above 0");
    publisher_ = create_publisher<sensor_msgs::msg::PointCloud2>("points", 5);
    timer_ = create_wall_timer(std::chrono::duration<double>(1.0 / rate), [this] { publish_next(); });
    RCLCPP_INFO(get_logger(), "Playing %zu scans at %.1f Hz", scans_.size(), rate);
  }

 private:
  void publish_next() {
    const lidar::Cloud cloud = lidar::read_scan(scans_[next_]);
    next_ = (next_ + 1) % scans_.size();  // start again at the end

    auto message = std::make_unique<sensor_msgs::msg::PointCloud2>();
    message->header.stamp = now();
    message->header.frame_id = "velodyne";
    sensor_msgs::PointCloud2Modifier modifier(*message);
    using Field = sensor_msgs::msg::PointField;
    modifier.setPointCloud2Fields(4, "x", 1, Field::FLOAT32, "y", 1, Field::FLOAT32,
                                  "z", 1, Field::FLOAT32, "intensity", 1, Field::FLOAT32);
    modifier.resize(cloud.size());
    std::memcpy(message->data.data(), cloud.data(), message->data.size());  // same layout as Point
    publisher_->publish(std::move(message));
  }

  std::vector<std::filesystem::path> scans_;
  std::size_t next_ = 0;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};

int main(int argc, char** argv) {
  rclcpp::init(argc, argv);
  int result = 0;
  try {
    rclcpp::spin(std::make_shared<KittiPlayer>());
  } catch (const std::exception& error) {
    RCLCPP_FATAL(rclcpp::get_logger("kitti_player"), "%s", error.what());
    result = 1;
  }
  rclcpp::shutdown();
  return result;
}
