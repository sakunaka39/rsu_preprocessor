#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <visualization_msgs/msg/marker.hpp>

class RSUPoseMarkerNode : public rclcpp::Node
{
public:
    RSUPoseMarkerNode()
    : Node("rsu_pose_marker")
    {
        pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
            "/rsu_pose", 10,
            std::bind(&RSUPoseMarkerNode::poseCallback, this, std::placeholders::_1)
        );

        marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>(
            "/rsu_pose_marker", 10
        );

        RCLCPP_INFO(this->get_logger(), "RSU Pose Marker Node started");
    }

private:
    void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
    {
        visualization_msgs::msg::Marker marker;
        marker.header.frame_id = "map";  // Autoware の基準座標系
        marker.header.stamp = this->now();
        marker.ns = "rsu_marker";
        marker.id = 0;
        marker.type = visualization_msgs::msg::Marker::SPHERE;
        marker.action = visualization_msgs::msg::Marker::ADD;

        // RSU位置
        marker.pose = msg->pose;

        // 表示サイズ
        marker.scale.x = 1.0;
        marker.scale.y = 1.0;
        marker.scale.z = 1.0;

        // 色（赤色, 不透明）
        marker.color.r = 1.0f;
        marker.color.g = 0.0f;
        marker.color.b = 0.0f;
        marker.color.a = 1.0f;

        marker.lifetime = rclcpp::Duration::from_seconds(0); // 消えない

        marker_pub_->publish(marker);
    }

    rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
    rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
};

int main(int argc, char **argv)
{
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<RSUPoseMarkerNode>());
    rclcpp::shutdown();
    return 0;
}
