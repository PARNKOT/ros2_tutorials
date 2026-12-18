#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <nav_msgs/msg/occupancy_grid.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <std_msgs/msg/header.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.hpp>
#include <tf2_ros/transform_listener.hpp>

#include "occupancy_grid/occupancy_grid.hpp"

class OccupancyGridNode : public rclcpp::Node
{
public:
  OccupancyGridNode()
  : Node("occupancy_grid_node"), tf_buffer_(get_clock()), tf_listener_(tf_buffer_, this)
  {
    rcl_interfaces::msg::ParameterDescriptor rate_descriptor;
    rate_descriptor.description = "Occupancy grid publication frequency in Hz";
    rate_descriptor.read_only = true;
    const auto publish_rate = declare_parameter<double>("publish_rate_hz", 5.0, rate_descriptor);
    if (!std::isfinite(publish_rate) || publish_rate <= 0.0 || publish_rate > 1e9) {
      throw std::invalid_argument("publish_rate_hz must be finite and in (0, 1e9]");
    }
    rcl_interfaces::msg::ParameterDescriptor frame_descriptor;
    frame_descriptor.description = "Fixed frame of the accumulated occupancy grid";
    frame_descriptor.read_only = true;
    map_frame_ = declare_parameter<std::string>("map_frame", "map", frame_descriptor);
    if (map_frame_.empty()) {
      throw std::invalid_argument("map_frame must not be empty");
    }

    rcl_interfaces::msg::ParameterDescriptor height_descriptor;
    height_descriptor.read_only = true;
    height_descriptor.description = "Ground elevation in the map frame in metres";
    ground_z_m_ = declare_parameter<double>("ground_z_m", 0.0, height_descriptor);
    height_descriptor.description = "Ground height tolerance at zero range in metres, capped at 0.15";
    ground_threshold_m_ = declare_parameter<double>(
      "ground_threshold_m", 0.05, height_descriptor);
    if (!std::isfinite(ground_z_m_) ||
      !std::isfinite(ground_threshold_m_) || ground_threshold_m_ < 0.0)
    {
      throw std::invalid_argument(
        "ground_z_m and ground_threshold_m must be finite, and the threshold must be non-negative");
    }
    height_descriptor.description = "Robot height including mounted sensors in metres";
    const double robot_height_m = declare_parameter<double>("robot_height_m", 0.60, height_descriptor);
    height_descriptor.description = "Extra height above the robot to include in the map in metres";
    const double height_margin_m = declare_parameter<double>("height_margin_m", 0.50, height_descriptor);
    max_observation_height_m_ = robot_height_m + height_margin_m;
    if (!std::isfinite(max_observation_height_m_) || robot_height_m <= 0.0 || height_margin_m < 0.0) {
      throw std::invalid_argument(
        "robot_height_m must be positive, height_margin_m must be non-negative, and their sum must be finite");
    }

    publisher_ = create_publisher<GridMsg>("occupancy_grid", rclcpp::QoS(1).transient_local());
    subscription_ = create_subscription<CloudMsg>(
      "/tugbot/lidar/omni/points", rclcpp::SensorDataQoS(),
      [this](const CloudMsg & msg) { UpdateFromCloud(msg); });
    publish_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / publish_rate),
      [this]() {
        if (map_header_) {
          publisher_->publish(occupancy_grid_.ToRosMsg(*map_header_));
        }
      });
  }

private:
  using CloudMsg = sensor_msgs::msg::PointCloud2;
  using GridMsg = nav_msgs::msg::OccupancyGrid;

  double GroundThresholdForRange(double range_m) const
  {
    constexpr double far_threshold_m = 0.15;
    constexpr double transition_range_m = 30.0;
    const double near_threshold_m = std::min(ground_threshold_m_, far_threshold_m);
    const double fraction = std::min(range_m / transition_range_m, 1.0);
    return near_threshold_m + fraction * (far_threshold_m - near_threshold_m);
  }

  void UpdateFromCloud(const CloudMsg & msg)
  {
    if (msg.width == 0 || msg.height == 0) {
      return;
    }

    const std::uint16_t byte_order = 1;
    const bool native_big_endian = *reinterpret_cast<const unsigned char *>(&byte_order) == 0;
    if (msg.is_bigendian != native_big_endian || msg.point_step < sizeof(float) ||
      msg.row_step != static_cast<std::uint64_t>(msg.width) * msg.point_step ||
      msg.data.size() != static_cast<std::uint64_t>(msg.row_step) * msg.height)
    {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Expected a packed PointCloud2 in native byte order");
      return;
    }

    try {
      using CoordinateIterator = sensor_msgs::PointCloud2ConstIterator<float>;
      CoordinateIterator x(msg, "x");
      CoordinateIterator y(msg, "y");
      CoordinateIterator z(msg, "z");
      auto map_from_cloud = tf2::Transform::getIdentity();
      if (msg.header.frame_id != map_frame_) {
        const auto transform = tf_buffer_.lookupTransform(
          map_frame_, msg.header.frame_id, rclcpp::Time(msg.header.stamp),
          rclcpp::Duration::from_seconds(0.1));
        tf2::fromMsg(transform.transform, map_from_cloud);
      }

      const auto& sensor = map_from_cloud.getOrigin();
      const double lidar_height_m = sensor.z() - ground_z_m_;
      std::vector<OccupancyGrid::Return> returns;
      returns.reserve(static_cast<std::size_t>(msg.width) * msg.height);
      std::size_t ground_points = 0;
      std::size_t overhead_points = 0;
      for (; x != x.end(); ++x, ++y, ++z) {
        const auto offset = map_from_cloud.getBasis() * tf2::Vector3(*x, *y, *z);
        const auto point = sensor + offset;
        if (std::isfinite(point.x()) && std::isfinite(point.y()) && std::isfinite(point.z())) {
          const double height_above_ground_m = lidar_height_m + offset.z();
          if (height_above_ground_m > max_observation_height_m_) {
            ++overhead_points;
            continue;
          }
          const bool is_ground =
            std::abs(height_above_ground_m) <= GroundThresholdForRange(offset.length());
          ground_points += is_ground;
          returns.push_back({{point.x(), point.y()}, !is_ground});
        }
      }

      RCLCPP_INFO(
        get_logger(),
        "Ground filter: removed %zu of %zu valid points, height filter: skipped %zu above %.3f m, "
        "LiDAR height %.3f m",
        ground_points, returns.size() + overhead_points, overhead_points,
        max_observation_height_m_, lidar_height_m);
      constexpr double hit_probability = 0.7;
      constexpr double free_probability = 0.4;
      const double hit_log_odds = std::log(hit_probability / (1.0 - hit_probability));
      const double free_log_odds = std::log(free_probability / (1.0 - free_probability));
      if (lidar_height_m <= max_observation_height_m_) {
        occupancy_grid_.UpdateScan({sensor.x(), sensor.y()}, returns, hit_log_odds, free_log_odds);
      } else {
        // The beam starts above the height band, so its full projection cannot clear cells.
        for (const auto& lidar_return : returns) {
          if (lidar_return.hits_obstacle) {
            const auto& endpoint = lidar_return.endpoint;
            occupancy_grid_.Update(endpoint.x, endpoint.y, hit_log_odds);
          }
        }
      }
      map_header_ = msg.header;
      map_header_->frame_id = map_frame_;
    } catch (const std::runtime_error & error) {
      RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000, "%s", error.what());
    }
  }

  OccupancyGrid occupancy_grid_{100, 100, 0.5};
  std::string map_frame_;
  double ground_z_m_;
  double ground_threshold_m_;
  double max_observation_height_m_;
  tf2_ros::Buffer tf_buffer_;
  tf2_ros::TransformListener tf_listener_;
  std::optional<std_msgs::msg::Header> map_header_;
  rclcpp::Publisher<GridMsg>::SharedPtr publisher_;
  rclcpp::Subscription<CloudMsg>::SharedPtr subscription_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OccupancyGridNode>());
  rclcpp::shutdown();
  return 0;
}
