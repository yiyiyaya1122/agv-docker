#include "agv_localization/slam_node.hpp"
#include <pcl_conversions/pcl_conversions.h>
#include <cmath>

namespace agv_localization {

SlamNode::SlamNode() : Node("slam_node") {
  // Declare parameters
  this->declare_parameter<double>("map_resolution", 0.05);
  this->declare_parameter<int>("map_size", 500);
  
  // Get parameters
  map_resolution_ = this->get_parameter("map_resolution").as_double();
  map_size_ = this->get_parameter("map_size").as_int();
  
  // Initialize pose
  pose_x_ = 0.0;
  pose_y_ = 0.0;
  pose_theta_ = 0.0;
  
  // Create subscriptions
  lidar_sub_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
    "/lidar/cloud", 10,
    std::bind(&SlamNode::lidarCallback, this, std::placeholders::_1));
  
  odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
    "odom", 10,
    std::bind(&SlamNode::odomCallback, this, std::placeholders::_1));
  
  // Create publishers
  slam_pose_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("slam_pose", 10);
  
  // Create transform broadcaster
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
  
  RCLCPP_INFO(this->get_logger(), "SLAM Node initialized");
  RCLCPP_INFO(this->get_logger(), "Map resolution: %.3f m", map_resolution_);
  RCLCPP_INFO(this->get_logger(), "Map size: %d x %d", map_size_, map_size_);
}

void SlamNode::lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
  // Convert ROS PointCloud2 to PCL
  pcl::PointCloud<pcl::PointXYZ> cloud;
  pcl::fromROSMsg(*msg, cloud);
  
  // Simple example: update pose based on point cloud centroid
  if (cloud.size() > 0) {
    float cx = 0, cy = 0, cz = 0;
    for (const auto& pt : cloud) {
      cx += pt.x;
      cy += pt.y;
      cz += pt.z;
    }
    cx /= cloud.size();
    cy /= cloud.size();
    cz /= cloud.size();
    
    // Mock SLAM: slightly adjust pose based on point cloud
    pose_x_ += cx * 0.001;
    pose_y_ += cy * 0.001;
    
    RCLCPP_DEBUG(this->get_logger(), 
      "Processed lidar cloud: %lu points, centroid (%.2f, %.2f, %.2f)",
      cloud.size(), cx, cy, cz);
  }
}

void SlamNode::odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
  // Fuse odometry with SLAM estimates (simple averaging for demo)
  pose_x_ = (pose_x_ + msg->pose.pose.position.x) / 2.0;
  pose_y_ = (pose_y_ + msg->pose.pose.position.y) / 2.0;
  
  // Extract yaw from quaternion
  auto& q = msg->pose.pose.orientation;
  pose_theta_ = std::atan2(2.0 * (q.w * q.z + q.x * q.y),
                          1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  
  // Publish fused SLAM pose
  auto slam_odom = nav_msgs::msg::Odometry();
  slam_odom.header.stamp = this->get_clock()->now();
  slam_odom.header.frame_id = "map";
  slam_odom.child_frame_id = "base_link";
  
  slam_odom.pose.pose.position.x = pose_x_;
  slam_odom.pose.pose.position.y = pose_y_;
  slam_odom.pose.pose.position.z = 0.0;
  
  slam_odom.pose.pose.orientation = q;
  
  slam_pose_pub_->publish(slam_odom);
  
  // Broadcast tf (map -> base_link)
  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = this->get_clock()->now();
  transform.header.frame_id = "map";
  transform.child_frame_id = "base_link";
  
  transform.transform.translation.x = pose_x_;
  transform.transform.translation.y = pose_y_;
  transform.transform.translation.z = 0.0;
  transform.transform.rotation = q;
  
  tf_broadcaster_->sendTransform(transform);
  
  RCLCPP_DEBUG(this->get_logger(), 
    "SLAM Pose: (%.2f, %.2f, %.2f)", pose_x_, pose_y_, pose_theta_);
}

}  // namespace agv_localization

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<agv_localization::SlamNode>());
  rclcpp::shutdown();
  return 0;
}
