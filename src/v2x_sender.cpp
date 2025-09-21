#include "rclcpp/rclcpp.hpp"
#include "vision_msgs/msg/detection3_d_array.hpp"
#include "autoware_auto_perception_msgs/msg/predicted_objects.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include <cmath>
#include <cctype>
#include <random>
#include <array>
#include <algorithm> 

class ObjectSenderNode : public rclcpp::Node
{
public:
  ObjectSenderNode() : Node("v2x_sender")
  {
    using std::placeholders::_1;

    // センサー位置（NDT等の結果）購読
    pose_sub_ = this->create_subscription<geometry_msgs::msg::PoseStamped>(
      "/rsu_pose", 10,
      std::bind(&ObjectSenderNode::poseCallback, this, _1));

    // 検出結果購読
    detection_sub_ = this->create_subscription<vision_msgs::msg::Detection3DArray>(
      "/detect_bbox3d", 10,
      std::bind(&ObjectSenderNode::detectionCallback, this, _1));

    // 変換後の物体配信
    publisher_ = this->create_publisher<autoware_auto_perception_msgs::msg::PredictedObjects>(
      "/perception/object_recognition/objects", 10);

    RCLCPP_INFO(this->get_logger(), "V2X Object Sender Node started");
  }

private:
  geometry_msgs::msg::PoseStamped current_pose_;
  bool pose_received_ = false;

  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<vision_msgs::msg::Detection3DArray>::SharedPtr detection_sub_;
  rclcpp::Publisher<autoware_auto_perception_msgs::msg::PredictedObjects>::SharedPtr publisher_;

  // UUID生成用ランダムエンジン
  std::random_device rd_;
  std::mt19937 gen_;
  std::uniform_int_distribution<> dis_;

  void poseCallback(const geometry_msgs::msg::PoseStamped::SharedPtr msg)
  {
    current_pose_ = *msg;
    pose_received_ = true;
  }

  void detectionCallback(const vision_msgs::msg::Detection3DArray::SharedPtr msg)
  {
    if (!pose_received_) {
      RCLCPP_WARN(this->get_logger(), "Pose not received yet, skipping detection.");
      return;
    }

    autoware_auto_perception_msgs::msg::PredictedObjects out_msg;
    out_msg.header.frame_id = "map";
    out_msg.header.stamp = this->now();

    double yaw = getYawFromQuaternion(current_pose_.pose.orientation);
    double cos_y = std::cos(yaw);
    double sin_y = std::sin(yaw);

    for (const auto& det : msg->detections)
    {
      autoware_auto_perception_msgs::msg::PredictedObject obj;

      // UUID生成してセット（16バイト）
      obj.object_id.uuid = generateUUID();

      obj.existence_probability = 1.0; // 仮
      obj.classification.resize(1);
      if (!det.results.empty()) {
        std::string class_id_str = det.results[0].hypothesis.class_id;
        if (is_digits(class_id_str)) {
          obj.classification[0].label = static_cast<uint8_t>(std::stoi(class_id_str));
        } else {
          obj.classification[0].label = 0;  // unknown
        }
        obj.classification[0].probability = det.results[0].hypothesis.score;
      }

      // ローカル座標
      double lx = det.bbox.center.position.x;
      double ly = det.bbox.center.position.y;
      double lz = det.bbox.center.position.z;

      // グローバル座標へ変換（yaw回転＋並進）
      double gx = current_pose_.pose.position.x + (lx * cos_y - ly * sin_y);
      double gy = current_pose_.pose.position.y + (lx * sin_y + ly * cos_y);
      double gz = current_pose_.pose.position.z + lz;

      obj.kinematics.initial_pose_with_covariance.pose.position.x = gx;
      obj.kinematics.initial_pose_with_covariance.pose.position.y = gy;
      obj.kinematics.initial_pose_with_covariance.pose.position.z = gz;

      // 姿勢はRSU姿勢と物体の相対姿勢を合成（簡易版はRSU姿勢をそのまま使用）
      obj.kinematics.initial_pose_with_covariance.pose.orientation = current_pose_.pose.orientation;

      obj.kinematics.initial_pose_with_covariance.covariance.fill(0.0);
      // obj.kinematics.has_position_covariance = false;

      obj.shape.type = autoware_auto_perception_msgs::msg::Shape::BOUNDING_BOX;
      obj.shape.dimensions = det.bbox.size;

      out_msg.objects.push_back(obj);
    }

    publisher_->publish(out_msg);
  }

  std::array<uint8_t, 16> generateUUID()
  {
    std::array<uint8_t, 16> uuid;
    for (auto& byte : uuid) {
      byte = static_cast<uint8_t>(dis_(gen_));
    }
    return uuid;
  }

  double getYawFromQuaternion(const geometry_msgs::msg::Quaternion &q)
  {
    double siny_cosp = 2.0 * (q.w * q.z + q.x * q.y);
    double cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z);
    return std::atan2(siny_cosp, cosy_cosp);
  }

  bool is_digits(const std::string &str) {
    return std::all_of(str.begin(), str.end(), ::isdigit);
  }
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<ObjectSenderNode>());
  rclcpp::shutdown();
  return 0;
}
