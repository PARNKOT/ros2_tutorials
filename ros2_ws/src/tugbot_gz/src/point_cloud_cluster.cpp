
#include <chrono>
#include <cstddef>
#include <memory>
#include <string>
#include <utility>
#include <vector>

// PCL
#include <pcl/io/pcd_io.h>
#include <pcl/point_types.h>
#include <pcl/visualization/pcl_visualizer.h>

// ROS2
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>

#include "types.hpp"
#include "clustering.hpp"
#include "ground_plane_segmenter.hpp"

using namespace std::chrono_literals;


class PointCloudCluster : public rclcpp::Node
{
private:
  void UpdateVisualization(const std::vector<cluster::Cluster>& clusters) {
    if (viewer_.wasStopped()) {
      return;
    }

    namespace vis = pcl::visualization;
    constexpr auto cloud_id = "lidar_cloud";

    viewer_.removeAllShapes();
    if (cloud_->empty()) {
      viewer_.removePointCloud(cloud_id);
    } else if (!viewer_.updatePointCloud(cloud_, cloud_id)) {
      viewer_.addPointCloud(cloud_, cloud_id);
      if (!camera_initialized_) {
        viewer_.resetCamera();
        camera_initialized_ = true;
      }
    }

    for (std::size_t i = 0; i < clusters.size(); ++i) {
      const auto box = clusters[i].GetVerticalObb();
      if (!box) {
        continue;
      }

      const auto id = "cluster_box_" + std::to_string(i);
      viewer_.addCube(box->center, Eigen::Quaternionf(box->matrix),
                      box->dimensions.x(), box->dimensions.y(), box->dimensions.z(), id);
      viewer_.setShapeRenderingProperties(vis::PCL_VISUALIZER_REPRESENTATION,
                                          vis::PCL_VISUALIZER_REPRESENTATION_WIREFRAME, id);
      viewer_.setShapeRenderingProperties(vis::PCL_VISUALIZER_COLOR, 0.0, 1.0, 1.0, id);
    }
    frame_updated_ = true;
  }

public:
  using MsgType = sensor_msgs::msg::PointCloud2;
  constexpr static auto kTopic = "/tugbot/lidar/omni/points";

  PointCloudCluster()
  : Node("point_cloud_cluster"),
    cloud_(std::make_shared<PclCloudType>()),
    viewer_("Cloud Viewer"),
    ground_segmenter_{10, 0.2},
    cluster_extractor_(0.4, 100, 20000)
  {

    auto topic_callback =
      [this](MsgType::SharedPtr msg) -> void {
        RCLCPP_INFO(this->get_logger(), "I heard: '%s'", msg->header.frame_id.data());
        if (msg->data.empty()) {
          cloud_->clear();
          UpdateVisualization({});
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

        const auto [coefficients, ground_indices, obstacles] = ground_segmenter_.Segment(cloud_);
        if (coefficients.values.size() >= 4) {
          RCLCPP_INFO(get_logger(), "Coefficients: %f, %f, %f, %f",
                      coefficients.values[0], coefficients.values[1],
                      coefficients.values[2], coefficients.values[3]);
        }

        std::vector<cluster::Cluster> clusters;
        if (!obstacles->empty()) {
          clusters = cluster_extractor_.Extract(obstacles);
        }
        RCLCPP_INFO(this->get_logger(), "Found clusters = %zu", clusters.size());

        // color
        for (const auto& idx : ground_indices->indices) {
          auto& point = cloud_->points[idx];
          point.g = 255;
        }

        UpdateVisualization(clusters);
        writer_.write<PclPointType>("cloud_cluster2.pcd", *cloud_, false);
      };
    subscription_ =
      this->create_subscription<MsgType>(kTopic, 10, topic_callback);
  }

  void Spin() {
    // PCLVisualizer and subscription callbacks must use the same thread.
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(get_node_base_interface());
    while (rclcpp::ok() && !viewer_.wasStopped()) {
      executor.spin_once(0ns);
      viewer_.spinOnce(10, std::exchange(frame_updated_, false));
    }
    if (rclcpp::ok()) {
      executor.spin();
    }
  }

private:
  PclCloudType::Ptr cloud_;
  pcl::visualization::PCLVisualizer viewer_;
  bool camera_initialized_ = false;
  bool frame_updated_ = false;
  GroundPlaneSegmenter ground_segmenter_;
  cluster::ClusterExtractor cluster_extractor_;
  pcl::PCDWriter writer_;

  rclcpp::Subscription<MsgType>::SharedPtr subscription_;
  // rclcpp::TimerBase::SharedPtr timer_;
  // rclcpp::Publisher<std_msgs::msg::String>::SharedPtr publisher_;
  // size_t count_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<PointCloudCluster>();
  node->Spin();
  rclcpp::shutdown();
  return 0;
}
