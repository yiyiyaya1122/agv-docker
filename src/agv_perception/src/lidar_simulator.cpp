#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <cmath>
#include <random>

class LidarSimulator : public rclcpp::Node
{
public:
  LidarSimulator()
  : Node("lidar_simulator"), angle_(0.0)
  {
    // 创建点云发布器
    lidar_publisher_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
      "lidar/points", 10);

    // 创建定时器，每100ms发布一次点云
    timer_ = this->create_wall_timer(
      std::chrono::milliseconds(100),
      std::bind(&LidarSimulator::publish_pointcloud, this));

    RCLCPP_INFO(this->get_logger(), "Lidar Simulator Started");
  }

private:
  void publish_pointcloud()
  {
    // 创建点云消息
    auto cloud = std::make_shared<sensor_msgs::msg::PointCloud2>();
    cloud->header.stamp = this->now();
    cloud->header.frame_id = "lidar_link";
    cloud->width = 1000;
    cloud->height = 1;
    cloud->is_bigendian = false;
    cloud->is_dense = true;

    // 定义点云的字段（x, y, z, intensity）
    sensor_msgs::PointCloud2Modifier modifier(*cloud);
    modifier.setPointCloud2Fields(4,
      "x", 1, sensor_msgs::msg::PointField::FLOAT32,
      "y", 1, sensor_msgs::msg::PointField::FLOAT32,
      "z", 1, sensor_msgs::msg::PointField::FLOAT32,
      "intensity", 1, sensor_msgs::msg::PointField::FLOAT32);
    modifier.resize(1000);

    // 获取迭代器
    sensor_msgs::PointCloud2Iterator<float> iter_x(*cloud, "x");
    sensor_msgs::PointCloud2Iterator<float> iter_y(*cloud, "y");
    sensor_msgs::PointCloud2Iterator<float> iter_z(*cloud, "z");
    sensor_msgs::PointCloud2Iterator<float> iter_intensity(*cloud, "intensity");

    // 生成扫描线
    std::random_device rd;
    std::mt19937 gen(rd());
    std::normal_distribution<> noise(0, 0.05);

    for (int i = 0; i < 1000; ++i) {
      // 创建一个圆形的点云（模拟激光雷达扫描）
      double angle = angle_ + (i * 2.0 * M_PI / 1000.0);
      double radius = 5.0;
      
      *iter_x = radius * std::cos(angle) + noise(gen);
      *iter_y = radius * std::sin(angle) + noise(gen);
      *iter_z = (i % 100) * 0.05 - 2.5 + noise(gen);  // 上下扫描
      *iter_intensity = 255.0 * (0.5 + 0.5 * std::sin(angle));

      ++iter_x;
      ++iter_y;
      ++iter_z;
      ++iter_intensity;
    }

    // 发布点云
    lidar_publisher_->publish(*cloud);

    // 更新旋转角度
    angle_ += 0.1;
    if (angle_ > 2.0 * M_PI) {
      angle_ = 0.0;
    }

    RCLCPP_DEBUG(this->get_logger(), "Published point cloud with 1000 points");
  }

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr lidar_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
  double angle_;
};

int main(int argc, char * argv[])
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<LidarSimulator>());
  rclcpp::shutdown();
  return 0;
}
