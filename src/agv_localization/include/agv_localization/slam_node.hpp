#ifndef AGV_LOCALIZATION_SLAM_NODE_HPP_
#define AGV_LOCALIZATION_SLAM_NODE_HPP_

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

namespace agv_localization {

class SlamNode : public rclcpp::Node {
public:
  SlamNode();
  
private:
  // ROS 2 publishers and subscribers
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr slam_pose_pub_;
  
  // Transform broadcaster
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  
  // Callbacks
  void lidarCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
  void odomCallback(const nav_msgs::msg::Odometry::SharedPtr msg);
  
  // SLAM parameters
  double map_resolution_;
  int map_size_;
  
  // Current pose estimate
  double pose_x_;
  double pose_y_;
  double pose_theta_;
};

}  // namespace agv_localization

#endif  // AGV_LOCALIZATION_SLAM_NODE_HPP_
