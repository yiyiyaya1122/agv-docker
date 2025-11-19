#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <geometry_msgs/msg/twist.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl_conversions/pcl_conversions.h>

class LidarProcessor : public rclcpp::Node
{
public:
  LidarProcessor()
  : Node("lidar_processor")
  {
    // 创建激光雷达点云订阅器
    lidar_subscription_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      "lidar/points", 10,
      std::bind(&LidarProcessor::lidar_callback, this, std::placeholders::_1));

    // 创建处理后的点云发布器
    processed_cloud_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "lidar/processed", 10);

    // 创建速度命令发布器
    cmd_vel_publisher_ = this->create_publisher<geometry_msgs::msg::Twist>(
      "cmd_vel", 10);

    RCLCPP_INFO(this->get_logger(), "Lidar Processor Node Started");
  }

private:
  void lidar_callback(const sensor_msgs::msg::PointCloud2::SharedPtr msg)
  {
    // 将ROS点云消息转换为PCL点云
    pcl::PointCloud<pcl::PointXYZI>::Ptr cloud(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::fromROSMsg(*msg, *cloud);

    RCLCPP_DEBUG(this->get_logger(), "Received point cloud with %lu points", cloud->size());

    // 点云处理：使用体素栅格进行下采样
    pcl::PointCloud<pcl::PointXYZI>::Ptr filtered_cloud(new pcl::PointCloud<pcl::PointXYZI>);
    pcl::VoxelGrid<pcl::PointXYZI> sor;
    sor.setInputCloud(cloud);
    sor.setLeafSize(0.1f, 0.1f, 0.1f);  // 10cm的体素大小
    sor.filter(*filtered_cloud);

    RCLCPP_INFO(this->get_logger(), "Filtered cloud: %lu points -> %lu points", 
                cloud->size(), filtered_cloud->size());

    // 将处理后的点云转换回ROS消息
    sensor_msgs::msg::PointCloud2 output;
    pcl::toROSMsg(*filtered_cloud, output);
    output.header.stamp = this->now();
    output.header.frame_id = "lidar_link";

    // 发布处理后的点云
    processed_cloud_publisher_->publish(output);

    // TODO: 添加更多激光雷达处理逻辑
    // 例如：障碍物检测、路径规划等
  }

  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_subscription_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr processed_cloud_publisher_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_vel_publisher_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarProcessor>());
  rclcpp::shutdown();
  return 0;
}