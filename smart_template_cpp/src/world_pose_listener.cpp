#include "geometry_msgs/msg/transform_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/static_transform_broadcaster.hpp"

#include <memory>

namespace smart_template_cpp
{

  class WorldPoseListener : public rclcpp::Node
  {
  public:
    WorldPoseListener()
    : Node("world_pose_listener"), broadcaster_(*this)
    {
      geometry_msgs::msg::TransformStamped identity;
      identity.transform.rotation.w = 1.0;
      broadcast_world_pose(identity);

      subscription_ = this->create_subscription<geometry_msgs::msg::TransformStamped>(
        "/world_pose", 10,
        [this](const geometry_msgs::msg::TransformStamped & pose) {
          broadcast_world_pose(pose);
          RCLCPP_INFO(this->get_logger(), "Updated static transform world -> base_link.");
        });
    }

  private:
    void broadcast_world_pose(geometry_msgs::msg::TransformStamped pose)
    {
      pose.header.stamp = this->get_clock()->now();
      pose.header.frame_id = "world";
      pose.child_frame_id = "base_link";
      broadcaster_.sendTransform(pose);
    }

    tf2_ros::StaticTransformBroadcaster broadcaster_;
    rclcpp::Subscription<geometry_msgs::msg::TransformStamped>::SharedPtr subscription_;
  };

}

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<smart_template_cpp::WorldPoseListener>());
  rclcpp::shutdown();
  return 0;
}
