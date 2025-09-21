#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/io/pcd_io.h>
#include <pcl/registration/icp.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/filters/filter.h>

#include <visualization_msgs/msg/marker.hpp>

class RsuLocalizationNode : public rclcpp::Node {
public:
  RsuLocalizationNode() : Node("rsu_localization") {
    // パラメータ取得
    this->declare_parameter<std::string>("map_pcd_file", "/autoware_v2x/autoware_map/ministop/pointcloud_map.pcd");
    this->get_parameter("map_pcd_file", map_pcd_file_);

    // マップ点群読み込み
    if (pcl::io::loadPCDFile<pcl::PointXYZ>(map_pcd_file_, *map_cloud_) == -1) {
      RCLCPP_ERROR(this->get_logger(), "Failed to load map file: %s", map_pcd_file_.c_str());
      rclcpp::shutdown();
    }

    // マップ点群をROS形式に変換してPublish
    pcl::toROSMsg(*map_cloud_, map_msg_);
    map_msg_.header.frame_id = "map";
    map_pub_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("map_cloud", 1);

    // サブスクライバ登録（センサー点群）
    sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "/velodyne_points", rclcpp::SensorDataQoS(),
      std::bind(&RsuLocalizationNode::pointcloud_callback, this, std::placeholders::_1));

    // 自己位置推定結果のパブリッシャ
    pub_ = this->create_publisher<geometry_msgs::msg::PoseStamped>("rsu_pose", 10);

    // RSU位置Marker用Publisher
    marker_pub_ = this->create_publisher<visualization_msgs::msg::Marker>("rsu_marker", 10);

    map_pub_->publish(map_msg_);
  }

private:
  void pointcloud_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    pcl::PointCloud<pcl::PointXYZ>::Ptr sensor_cloud(new pcl::PointCloud<pcl::PointXYZ>);
    pcl::fromROSMsg(*msg, *sensor_cloud);

    // NaN除去
    std::vector<int> indices;
    pcl::removeNaNFromPointCloud(*sensor_cloud, *sensor_cloud, indices);

    if (sensor_cloud->empty()) {
      RCLCPP_WARN(this->get_logger(), "入力点群が空です（NaN除去後）");
      return;
    }

    // マップ点群側も初回だけNaN除去しておく
    static bool map_filtered = false;
    if (!map_filtered) {
      pcl::removeNaNFromPointCloud(*map_cloud_, *map_cloud_, indices);
      map_filtered = true;
    }

    // ICP
    pcl::IterativeClosestPoint<pcl::PointXYZ, pcl::PointXYZ> icp;
    icp.setInputSource(sensor_cloud);
    icp.setInputTarget(map_cloud_);
    pcl::PointCloud<pcl::PointXYZ> Final;
    icp.align(Final);

    if (icp.hasConverged()) {
      Eigen::Matrix4f transformation = icp.getFinalTransformation();
      geometry_msgs::msg::PoseStamped pose_msg;
      pose_msg.header = msg->header;
      pose_msg.header.frame_id = "map";
      pose_msg.pose.position.x = transformation(0, 3);
      pose_msg.pose.position.y = transformation(1, 3);
      pose_msg.pose.position.z = transformation(2, 3);

      Eigen::Matrix3f rot = transformation.block<3,3>(0,0);
      Eigen::Quaternionf q(rot);
      pose_msg.pose.orientation.x = q.x();
      pose_msg.pose.orientation.y = q.y();
      pose_msg.pose.orientation.z = q.z();
      pose_msg.pose.orientation.w = q.w();

      pub_->publish(pose_msg);

      RCLCPP_INFO(this->get_logger(), "RSU位置推定 x=%.2f y=%.2f z=%.2f",
                  pose_msg.pose.position.x,
                  pose_msg.pose.position.y,
                  pose_msg.pose.position.z);

      // RSU位置Marker作成
      visualization_msgs::msg::Marker marker;
      marker.header.frame_id = "map";
      marker.header.stamp = this->now();
      marker.ns = "rsu";
      marker.id = 0;
      marker.type = visualization_msgs::msg::Marker::SPHERE;
      marker.action = visualization_msgs::msg::Marker::ADD;
      marker.pose.position.x = transformation(0, 3);
      marker.pose.position.y = transformation(1, 3);
      marker.pose.position.z = transformation(2, 3);
      marker.pose.orientation.w = 1.0;
      marker.scale.x = 1.0;
      marker.scale.y = 1.0;
      marker.scale.z = 1.0;
      marker.color.r = 1.0f;
      marker.color.g = 0.0f;
      marker.color.b = 0.0f;
      marker.color.a = 1.0f;

      marker_pub_->publish(marker);

    } else {
      RCLCPP_WARN(this->get_logger(), "ICPが収束しませんでした");
    }
  }

  std::string map_pcd_file_;
  pcl::PointCloud<pcl::PointXYZ>::Ptr map_cloud_ = pcl::PointCloud<pcl::PointXYZ>::Ptr(new pcl::PointCloud<pcl::PointXYZ>);
  std::vector<int> dummy_indices_;
  sensor_msgs::msg::PointCloud2 map_msg_;

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr pub_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr map_pub_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr marker_pub_;
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<RsuLocalizationNode>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
