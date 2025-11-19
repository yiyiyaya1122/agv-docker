#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <nav_msgs/msg/path.hpp>

class MotionPlanner : public rclcpp::Node {
public:
  MotionPlanner() : Node("motion_planner") {
    // Create publisher for motion commands
    cmd_vel_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("cmd_vel", 10);
    
    // Timer for motion planning loop
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&MotionPlanner::plannerCallback, this));
    
    RCLCPP_INFO(this->get_logger(), "Motion Planner initialized");
  }
  
private:
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
  
  void plannerCallback() {
    // Simple example: move forward and turn
    auto cmd = geometry_msgs::msg::Twist();
    cmd.linear.x = 0.5;   // 0.5 m/s forward
    cmd.angular.z = 0.1;  // 0.1 rad/s rotation
    
    cmd_vel_pub_->publish(cmd);
    
    RCLCPP_DEBUG(this->get_logger(), "Published motion command");
  }
};

int main(int argc, char * argv[]) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MotionPlanner>());
  rclcpp::shutdown();
  return 0;
}
