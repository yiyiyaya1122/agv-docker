#include <rclcpp/rclcpp.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <tf2/LinearMath/Quaternion.h>
#include <cmath>

class OdometryNode : public rclcpp::Node {
public:
  OdometryNode() : Node("odometry_node") {
    // Create subscription for IMU data (encoder or wheel odometry)
    imu_sub_ = this->create_subscription<sensor_msgs::msg::Imu>(
      "imu", 10,
      std::bind(&OdometryNode::imuCallback, this, std::placeholders::_1));
    
    // Create odometry publisher
    odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
    
    // Create transform broadcaster
    tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(this);
    
    // Timer for periodic odometry update
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(50),
      std::bind(&OdometryNode::updateOdometry, this));
    
    // Initialize pose
    x_ = 0.0;
    y_ = 0.0;
    theta_ = 0.0;
    
    last_time_ = this->get_clock()->now();
    
    RCLCPP_INFO(this->get_logger(), "Odometry Node initialized");
  }
  
private:
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr imu_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  
  double x_, y_, theta_;
  double vx_, vy_, vth_;
  rclcpp::Time last_time_;
  
  void imuCallback(const sensor_msgs::msg::Imu::SharedPtr msg) {
    // Extract angular velocity from IMU
    vth_ = msg->angular_velocity.z;
    
    // Extract linear acceleration and integrate
    static double vx_filtered = 0.0;
    vx_filtered = vx_filtered * 0.7 + msg->linear_acceleration.x * 0.3;  // Low-pass filter
    vx_ = vx_filtered * 0.1;  // Scale factor
    
    RCLCPP_DEBUG(this->get_logger(), "IMU: vx=%.3f, vth=%.3f", vx_, vth_);
  }
  
  void updateOdometry() {
    auto current_time = this->get_clock()->now();
    double dt = (current_time - last_time_).seconds();
    last_time_ = current_time;
    
    // Integrate velocity to update pose
    double delta_x = vx_ * dt;
    double delta_theta = vth_ * dt;
    
    x_ += delta_x * std::cos(theta_ + delta_theta / 2.0);
    y_ += delta_x * std::sin(theta_ + delta_theta / 2.0);
    theta_ += delta_theta;
    
    // Publish odometry
    auto odom = nav_msgs::msg::Odometry();
    odom.header.stamp = current_time;
    odom.header.frame_id = "odom";
    odom.child_frame_id = "base_link";
    
    odom.pose.pose.position.x = x_;
    odom.pose.pose.position.y = y_;
    odom.pose.pose.position.z = 0.0;
    
    // Convert theta to quaternion
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, theta_);
    
    odom.pose.pose.orientation.x = q.x();
    odom.pose.pose.orientation.y = q.y();
    odom.pose.pose.orientation.z = q.z();
    odom.pose.pose.orientation.w = q.w();
    
    odom.twist.twist.linear.x = vx_;
    odom.twist.twist.angular.z = vth_;
    
    odom_pub_->publish(odom);
    
    // Broadcast tf (odom -> base_link)
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = current_time;
    transform.header.frame_id = "odom";
    transform.child_frame_id = "base_link";
    
    transform.transform.translation.x = x_;
    transform.transform.translation.y = y_;
    transform.transform.translation.z = 0.0;
    transform.transform.rotation.x = q.x();
    transform.transform.rotation.y = q.y();
    transform.transform.rotation.z = q.z();
    transform.transform.rotation.w = q.w();
    
    tf_broadcaster_->sendTransform(transform);
  }
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<OdometryNode>());
  rclcpp::shutdown();
  return 0;
}
