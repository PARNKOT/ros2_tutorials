
#include <chrono>
#include <cstddef>
#include <memory>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

// PCL
#include <pcl/common/angles.h>
#include <pcl/ModelCoefficients.h>
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/sample_consensus/method_types.h>
#include <pcl/sample_consensus/model_types.h>
#include <pcl/segmentation/sac_segmentation.h>
#include <pcl/filters/extract_indices.h>
#include <pcl/visualization/pcl_visualizer.h>

// ROS2
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>

#include "types.hpp"
#include "clustering.hpp"

using namespace std::chrono_literals;


class OccupancyGrid {
public:
    using CellOccupancy = double;
    using Grid = std::vector<std::vector<CellOccupancy>>;

    OccupancyGrid(std::size_t width, std::size_t height, double resolution) :
    width_{width}, height_{height}, resolution_{resolution} {
        grid_.resize(height_);
        for (auto& row : grid_) {
            row.assign(width_, CellOccupancy{});
        }
    }

    void Update(double x, double y, CellOccupancy val) {
        cell_col = y / resolution_ - height_/2;
        cell_row = x / resolution_ - width_/2

        grid_[cell_col][cell_row] += val;
    }

    nav_msgs::msg::OccupancyGrid ToRosMsg() {

    }

private:
    Grid grid_;

    double resolution_ = 0.0;
    std::size_t width_ = 0;
    std::size_t height_ = 0;
};


class OccupancyGridNode : public rclcpp::Node
{
private:

public:
  using MsgType = sensor_msgs::msg::PointCloud2;
  constexpr static auto kTopic = "/tugbot/lidar/omni/points";

  OccupancyGridNode()
  : Node("occupancy_grid_node"),
    cloud_(std::make_shared<PclCloudType>()),
    occupancy_grid_{200, 200, 0.5},
  {

    auto topic_callback =
      [this](MsgType::SharedPtr msg) -> void {
        if (msg->data.empty()) {
          cloud_->clear();
          return;
        }

        sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
        sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
        sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

        cloud_->width = msg->width;
        cloud_->height = msg->height;
        cloud_->is_dense = msg->is_dense;

        cloud_->points.clear();
        cloud_->points.reserve(msg->width * msg->height);
        for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
          float x = *iter_x;
          float y = *iter_y;
          float z = *iter_z;
          cloud_->points.emplace_back(x, y, z, 255, 0, 0);
        }
      };
    subscription_ =
      this->create_subscription<MsgType>(kTopic, 10, topic_callback);
  }
private:
  PclCloudType::Ptr cloud_;
  OccupancyGrid occupancy_grid_;
  rclcpp::Subscription<MsgType>::SharedPtr subscription_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PointCloudCluster>();
  node->Spin();
  rclcpp::shutdown();
  return 0;
}
