#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <geometry_msgs/msg/transform_stamped.hpp>

class SensorTFBroadcasterNode : public rclcpp::Node
{
public:
  SensorTFBroadcasterNode()
  : Node("sensor_tf_broadcaster")
  {
    // Transform Broadcaster初期化
    tf_broadcaster_ = std::make_shared<tf2_ros::TransformBroadcaster>(this);

    // センサー姿勢購読
    sub_pose_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/rsu_pose", 10,
      std::bind(&SensorTFBroadcasterNode::poseCallback, this, std::placeholders::_1));
  }

private:
  void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    geometry_msgs::msg::TransformStamped t;

    // 親フレームと子フレームを設定
    t.header.stamp = this->get_clock()->now();
    t.header.frame_id = "map";           // 基準座標系
    t.child_frame_id = "velodyne";       // センサー座標系

    // 位置
    t.transform.translation.x = msg->pose.position.x;
    t.transform.translation.y = msg->pose.position.y;
    t.transform.translation.z = msg->pose.position.z;

    // 姿勢
    t.transform.rotation = msg->pose.orientation;

    // TF配信
    tf_broadcaster_->sendTransform(t);
  }

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr sub_pose_;
  std::shared_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SensorTFBroadcasterNode>());
  rclcpp::shutdown();
  return 0;
}
