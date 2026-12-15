#include <algorithm>
#include <memory>
#include <vector>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Transform.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_msgs/msg/tf_message.hpp>
#include <tf2_ros/transform_broadcaster.hpp>

namespace
{
constexpr auto kModel = "tugbot";
constexpr auto kGazeboBase = "tugbot/base_link";
constexpr auto kBase = "base_link";
constexpr auto kMap = "map";

class GroundTruthTf : public rclcpp::Node
{
public:
  GroundTruthTf()
  : Node("ground_truth_tf"), broadcaster_(*this)
  {
    subscription_ = create_subscription<tf2_msgs::msg::TFMessage>(
      "/tugbot/ground_truth/poses", rclcpp::SensorDataQoS(),
      [this](const tf2_msgs::msg::TFMessage & message) { publish(message); });
  }

private:
  using TransformStamped = geometry_msgs::msg::TransformStamped;

  void publish(const tf2_msgs::msg::TFMessage & message)
  {
    const auto & poses = message.transforms;
    const auto model = std::find_if(
      poses.begin(), poses.end(),
      [](const auto & pose) {return pose.child_frame_id == kModel;});
    const auto base = std::find_if(
      poses.begin(), poses.end(), [](const auto & pose) {
        return pose.child_frame_id == kGazeboBase && pose.header.frame_id == kModel;
      });
    if (model == poses.end() || base == poses.end()) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 5000,
        "Expected Tugbot model and base link poses in the same Gazebo message");
      return;
    }

    tf2::Transform world_to_model;
    tf2::Transform model_to_base;
    tf2::fromMsg(model->transform, world_to_model);
    tf2::fromMsg(base->transform, model_to_base);
    const auto base_to_model = model_to_base.inverse();

    std::vector<TransformStamped> transforms;
    transforms.reserve(poses.size() - 1);
    auto root = *base;
    root.header.frame_id = kMap;
    root.child_frame_id = kBase;
    root.transform = tf2::toMsg(world_to_model * model_to_base);
    transforms.push_back(root);

    for (const auto & pose : poses) {
      if (&pose == &*model || &pose == &*base) {
        continue;
      }
      auto transform = pose;
      if (pose.header.frame_id == kModel) {
        // Gazebo publishes links relative to the model, not to base_link.
        tf2::Transform model_to_link;
        tf2::fromMsg(pose.transform, model_to_link);
        transform.transform = tf2::toMsg(base_to_model * model_to_link);
        transform.header.frame_id = kBase;
      } else if (pose.header.frame_id == kGazeboBase) {
        transform.header.frame_id = kBase;
      }
      // Preserve the simulation timestamp and each sensor's scoped frame ID.
      transforms.push_back(transform);
    }
    broadcaster_.sendTransform(transforms);
  }

  tf2_ros::TransformBroadcaster broadcaster_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr subscription_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<GroundTruthTf>());
  rclcpp::shutdown();
  return 0;
}
