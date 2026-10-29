
#include <chrono>
#include <memory>
#include <string>

#include <pcl/visualization/cloud_viewer.h>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

using namespace std::chrono_literals;

class PointCloudCluster : public rclcpp::Node
{
public:
  using MsgType = sensor_msgs::msg::PointCloud2;
  constexpr static auto kTopic = "/world/world_demo/model/tugbot/link/scan_omni/sensor/scan_omni/scan/points";

  PointCloudCluster()
  : Node("point_cloud_cluster"),
    cloud_(std::make_shared<pcl::PointCloud<pcl::PointXYZ>>()),
    viewer_("Cloud Viewer")
  {

    auto topic_callback =
      [this](MsgType::SharedPtr msg) -> void {
        RCLCPP_INFO(this->get_logger(), "I heard: '%s'", msg->header.frame_id.data());
        RCLCPP_INFO(this->get_logger(), "Create iters");
        sensor_msgs::PointCloud2ConstIterator<float> iter_x(*msg, "x");
        sensor_msgs::PointCloud2ConstIterator<float> iter_y(*msg, "y");
        sensor_msgs::PointCloud2ConstIterator<float> iter_z(*msg, "z");

        RCLCPP_INFO(this->get_logger(), "Set cloud width and height");

        cloud_->width = msg->width;
        cloud_->height = msg->height;
        cloud_->is_dense = msg->is_dense;

        RCLCPP_INFO(this->get_logger(), "Iterate over PointCloud2");
        cloud_->points.clear();
        cloud_->points.reserve(msg->width * msg->height);
        for (; iter_x != iter_x.end(); ++iter_x, ++iter_y, ++iter_z) {
          float x = *iter_x;
          float y = *iter_y;
          float z = *iter_z;
          cloud_->points.emplace_back(x, y, z);
        }

        viewer_.showCloud(cloud_);
      };
    subscription_ =
      this->create_subscription<MsgType>(kTopic, 10, topic_callback);
  }

private:
  pcl::PointCloud<pcl::PointXYZ>::Ptr cloud_;
  pcl::visualization::CloudViewer viewer_;
  rclcpp::Subscription<MsgType>::SharedPtr subscription_;
  // rclcpp::TimerBase::SharedPtr timer_;
  // rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  // size_t count_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<PointCloudCluster>());
  rclcpp::shutdown();
  return 0;
}
