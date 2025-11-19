#include "lidar_perception.h"
#include <rclcpp/rclcpp.hpp>

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<lidar_perception::LidarPerception>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}           