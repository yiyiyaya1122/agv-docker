#include "agv_control/motor_controller.hpp"

namespace agv_control {

MotorController::MotorController() : Node("motor_controller") {
  // Declare parameters
  this->declare_parameter<double>("max_velocity", 1.0);
  this->declare_parameter<double>("wheel_separation", 0.5);
  this->declare_parameter<double>("wheel_radius", 0.1);
  
  // Get parameters
  max_velocity_ = this->get_parameter("max_velocity").as_double();
  wheel_separation_ = this->get_parameter("wheel_separation").as_double();
  wheel_radius_ = this->get_parameter("wheel_radius").as_double();
  
  // Create subscriptions
  cmd_vel_sub_ = this->create_subscription<geometry_msgs::msg::Twist>(
    "cmd_vel", 10,
    std::bind(&MotorController::cmdVelCallback, this, std::placeholders::_1));
  
  joy_sub_ = this->create_subscription<sensor_msgs::msg::Joy>(
    "joy", 10,
    std::bind(&MotorController::joyCallback, this, std::placeholders::_1));
  
  // Create publishers
  left_wheel_pub_ = this->create_publisher<std_msgs::msg::Float32>("left_wheel_cmd", 10);
  right_wheel_pub_ = this->create_publisher<std_msgs::msg::Float32>("right_wheel_cmd", 10);
  
  RCLCPP_INFO(this->get_logger(), "Motor Controller initialized");
  RCLCPP_INFO(this->get_logger(), "Max velocity: %.2f m/s", max_velocity_);
  RCLCPP_INFO(this->get_logger(), "Wheel separation: %.2f m", wheel_separation_);
  RCLCPP_INFO(this->get_logger(), "Wheel radius: %.2f m", wheel_radius_);
}

void MotorController::cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg) {
  double left_vel, right_vel;
  computeMotorCommands(msg->linear.x, msg->angular.z, left_vel, right_vel);
  
  auto left_msg = std_msgs::msg::Float32();
  left_msg.data = left_vel;
  left_wheel_pub_->publish(left_msg);
  
  auto right_msg = std_msgs::msg::Float32();
  right_msg.data = right_vel;
  right_wheel_pub_->publish(right_msg);
  
  RCLCPP_DEBUG(this->get_logger(), 
    "Cmd Vel -> Left: %.3f, Right: %.3f (Linear: %.3f, Angular: %.3f)",
    left_vel, right_vel, msg->linear.x, msg->angular.z);
}

void MotorController::joyCallback(const sensor_msgs::msg::Joy::SharedPtr msg) {
  // Example: use joystick axes for manual control
  // Assuming left stick vertical for linear velocity, right stick horizontal for angular
  if (msg->axes.size() >= 4) {
    double linear_x = msg->axes[1] * max_velocity_;  // Left stick Y
    double angular_z = msg->axes[2] * 1.0;            // Right stick X
    
    double left_vel, right_vel;
    computeMotorCommands(linear_x, angular_z, left_vel, right_vel);
    
    auto left_msg = std_msgs::msg::Float32();
    left_msg.data = left_vel;
    left_wheel_pub_->publish(left_msg);
    
    auto right_msg = std_msgs::msg::Float32();
    right_msg.data = right_vel;
    right_wheel_pub_->publish(right_msg);
  }
}

void MotorController::computeMotorCommands(double linear_x, double angular_z,
                                          double& left_wheel_vel, double& right_wheel_vel) {
  // Differential drive kinematic model
  // left_wheel_vel = (linear_x - angular_z * wheel_separation / 2) / wheel_radius
  // right_wheel_vel = (linear_x + angular_z * wheel_separation / 2) / wheel_radius
  
  double half_sep = wheel_separation_ / 2.0;
  left_wheel_vel = (linear_x - angular_z * half_sep) / wheel_radius_;
  right_wheel_vel = (linear_x + angular_z * half_sep) / wheel_radius_;
  
  // Clamp to max velocity (in rad/s)
  double max_rad_per_sec = max_velocity_ / wheel_radius_;
  left_wheel_vel = std::max(-max_rad_per_sec, std::min(left_wheel_vel, max_rad_per_sec));
  right_wheel_vel = std::max(-max_rad_per_sec, std::min(right_wheel_vel, max_rad_per_sec));
}

}  // namespace agv_control

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<agv_control::MotorController>());
  rclcpp::shutdown();
  return 0;
}
