#ifndef OBSTACLE_DETECT_IFM_TYPES_H
#define OBSTACLE_DETECT_IFM_TYPES_H

#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>

// 如果需要自定义点类型，取消注释以下代码
/*
struct PointXYZIR
{
    PCL_ADD_POINT4D;                    // quad-word XYZ
    float    intensity;                 ///< laser intensity reading
    uint16_t ring;                      ///< laser ring number
    EIGEN_MAKE_ALIGNED_OPERATOR_NEW     // ensure proper alignment
} EIGEN_ALIGN16;

POINT_CLOUD_REGISTER_POINT_STRUCT(PointXYZIR,
                                  (float, x, x)
                                  (float, y, y)
                                  (float, z, z)
                                  (float, intensity, intensity)
                                  (uint16_t, ring, ring))
*/

// 使用标准的PCL点类型
typedef pcl::PointXYZI VPoint; 
typedef pcl::PointCloud<VPoint> VPointCloud;

using IPoint = pcl::PointXYZI;
using IPointCloud = pcl::PointCloud<IPoint>;

// 工具函数：计算平方
template <typename T>
T X2(const T &x) { return x * x; }

// ROS2消息转换辅助函数
namespace pcl_utils 
{
    
  // PCL点云转ROS2消息
  inline sensor_msgs::msg::PointCloud2 toROSMsg(const VPointCloud& cloud, 
                                                const std::string& frame_id = "base_link") 
  {
      sensor_msgs::msg::PointCloud2 msg;
      pcl::toROSMsg(cloud, msg);
      msg.header.frame_id = frame_id;
      msg.header.stamp = rclcpp::Clock().now();
      return msg;
  }

  // ROS2消息转PCL点云
  inline void fromROSMsg(const sensor_msgs::msg::PointCloud2& msg, VPointCloud& cloud) 
  {
      pcl::fromROSMsg(msg, cloud);
  }

} // namespace pcl_utils

#endif