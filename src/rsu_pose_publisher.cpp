#include "rclcpp/rclcpp.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "visualization_msgs/msg/marker.hpp"
#include <tf2/LinearMath/Quaternion.h>
#include <cmath>

class DebugPosePublisher : public rclcpp::Node
{
public:
  DebugPosePublisher() : Node("rsu_pose_publisher")
  {
    // パラメータの宣言と取得
    this->declare_parameter<double>("x", -138.5);
    this->declare_parameter<double>("y", -25.9);
    this->declare_parameter<double>("z", 0.0);
    this->declare_parameter<double>("roll", 0.0);
    this->declare_parameter<double>("pitch", 0.0);
    this->declare_parameter<double>("yaw", 147.0);

    this->get_parameter("x", x_);
    this->get_parameter("y", y_);
    this->get_parameter("z", z_);
    this->get_parameter("roll", roll_);
    this->get_parameter("pitch", pitch_);
    this->get_parameter("yaw", yaw_);

    pose_pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("/rsu_pose", 10);
    marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("/rsu_marker", 10);

    timer_ = this->create_wall_timer(
      std::chrono::seconds(1),
      std::bind(&DebugPosePublisher::publish_pose_and_marker, this));
  }

private:
  void publish_pose_and_marker()
  {
    auto now = this->get_clock()->now();

    // PoseStampedメッセージ
    double yaw_rad = yaw_ * M_PI / 180.0;

    tf2::Quaternion q;
    q.setRPY(roll_, pitch_, yaw_rad);

    geometry_msgs::msg::PoseStamped pose_msg;
    pose_msg.header.stamp = now;
    pose_msg.header.frame_id = "map";
    pose_msg.pose.position.x = x_;
    pose_msg.pose.position.y = y_;
    pose_msg.pose.position.z = z_;
    pose_msg.pose.orientation.x = q.x();
    pose_msg.pose.orientation.y = q.y();
    pose_msg.pose.orientation.z = q.z();
    pose_msg.pose.orientation.w = q.w();

    pose_pub_->publish(pose_msg);

    // Markerメッセージ
    visualization_msgs::msg::Marker marker_msg;
    marker_msg.header.stamp = now;
    marker_msg.header.frame_id = "map";
    marker_msg.ns = "debug_sensor";
    marker_msg.id = 0;
    marker_msg.type = visualization_msgs::msg::Marker::SPHERE;
    marker_msg.action = visualization_msgs::msg::Marker::ADD;
    marker_msg.pose = pose_msg.pose;
    marker_msg.scale.x = 1.0;
    marker_msg.scale.y = 1.0;
    marker_msg.scale.z = 1.0;
    marker_msg.color.r = 1.0f;
    marker_msg.color.g = 0.0f;
    marker_msg.color.b = 0.0f;
    marker_msg.color.a = 1.0f;

    marker_pub_->publish(marker_msg);

    RCLCPP_INFO(this->get_logger(), "Published debug pose and marker");
  }

  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pose_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  double x_, y_, z_, roll_, pitch_, yaw_;
};

int main(int argc, char *argv[])
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<DebugPosePublisher>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}