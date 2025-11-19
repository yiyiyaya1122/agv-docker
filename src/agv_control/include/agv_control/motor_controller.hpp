#ifndef AGV_CONTROL_MOTOR_CONTROLLER_HPP_
#define AGV_CONTROL_MOTOR_CONTROLLER_HPP_

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <sensor_msgs/msg/joy.hpp>
#include <std_msgs/msg/float32.hpp>

namespace agv_control {

class MotorController : public rclcpp::Node {
public:
  MotorController();
  
private:
  // ROS 2 publishers and subscribers
  rclcpp::Subscription<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Joy>::SharedPtr joy_sub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr left_wheel_pub_;
  rclcpp::Publisher<std_msgs::msg::Float32>::SharedPtr right_wheel_pub_;
  
  // Callbacks
  void cmdVelCallback(const geometry_msgs::msg::Twist::SharedPtr msg);
  void joyCallback(const sensor_msgs::msg::Joy::SharedPtr msg);
  
  // Motor control parameters
  double max_velocity_;
  double wheel_separation_;
  double wheel_radius_;
  
  // Helper function to convert velocity to motor commands
  void computeMotorCommands(double linear_x, double angular_z, 
                           double& left_wheel_vel, double& right_wheel_vel);
};

}  // namespace agv_control

#endif  // AGV_CONTROL_MOTOR_CONTROLLER_HPP_
