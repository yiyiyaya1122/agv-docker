#ifndef OBSTACLE_DETECTION_IFM_PCL_CLIP_H
#define OBSTACLE_DETECTION_IFM_PCL_CLIP_H

#include <rclcpp/rclcpp.hpp>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <string>
#include <memory>
#include "types.h"

namespace perception
{
  struct ClipParameters {
    double roi_x_min = 0.0;
    double roi_x_max = 10.0;
    double roi_y_min = -5.0;
    double roi_y_max = 5.0;
    double roi_z_min = -1.0;
    double roi_z_max = 10.0;
    
    double vehicle_x_min = -1.2;
    double vehicle_x_max = 3.0;
    double vehicle_y_min = -1.0;
    double vehicle_y_max = 1.0;
    double vehicle_z_min = -0.5;
    double vehicle_z_max = 2.2;
  };

  class PclClip : public rclcpp::Node
  {
  public:
    explicit PclClip(const rclcpp::NodeOptions& options = rclcpp::NodeOptions());
    virtual ~PclClip() = default;
    
    // 禁用拷贝和赋值
    PclClip(const PclClip&) = delete;
    PclClip& operator=(const PclClip&) = delete;
    
    VPointCloud::Ptr getPcl(const VPointCloud::ConstPtr& in) const;
    VPointCloud::Ptr clipVehicle(const VPointCloud::ConstPtr& in) const;
    const ClipParameters& getParameters() const { return params_; }
    
  private:
    void declareParameters();
    void loadParameters();
    void validateParameters();
    bool isInRange(double value, double min, double max) const;
    
    ClipParameters params_;
  };

}  // namespace percetion

#endif