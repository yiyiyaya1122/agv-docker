#include "pcl_clip.h"
#include <rclcpp/logger.hpp>
#include <rclcpp/parameter.hpp>

namespace perception
{

    PclClip::PclClip(const rclcpp::NodeOptions& options) 
        : Node("pcl_clip", options)
    {
        RCLCPP_INFO(this->get_logger(), "Initializing PCL Clip node");
        
        declareParameters();
        loadParameters();
        validateParameters();
        
        RCLCPP_INFO(this->get_logger(), "PCL Clip node initialized successfully");
    }

    void PclClip::declareParameters()
    {
        // ROI参数
        this->declare_parameter<double>("roi_x_min", params_.roi_x_min);
        this->declare_parameter<double>("roi_x_max", params_.roi_x_max);
        this->declare_parameter<double>("roi_y_min", params_.roi_y_min);
        this->declare_parameter<double>("roi_y_max", params_.roi_y_max);
        this->declare_parameter<double>("roi_z_min", params_.roi_z_min);
        this->declare_parameter<double>("roi_z_max", params_.roi_z_max);
        
        // 车辆区域参数
        this->declare_parameter<double>("vehicle_x_min", params_.vehicle_x_min);
        this->declare_parameter<double>("vehicle_x_max", params_.vehicle_x_max);
        this->declare_parameter<double>("vehicle_y_min", params_.vehicle_y_min);
        this->declare_parameter<double>("vehicle_y_max", params_.vehicle_y_max);
        this->declare_parameter<double>("vehicle_z_min", params_.vehicle_z_min);
        this->declare_parameter<double>("vehicle_z_max", params_.vehicle_z_max);
    }

    void PclClip::loadParameters()
    {
        // ROI参数
        this->get_parameter("roi_x_min", params_.roi_x_min);
        this->get_parameter("roi_x_max", params_.roi_x_max);
        this->get_parameter("roi_y_min", params_.roi_y_min);
        this->get_parameter("roi_y_max", params_.roi_y_max);
        this->get_parameter("roi_z_min", params_.roi_z_min);
        this->get_parameter("roi_z_max", params_.roi_z_max);
        
        // 车辆区域参数
        this->get_parameter("vehicle_x_min", params_.vehicle_x_min);
        this->get_parameter("vehicle_x_max", params_.vehicle_x_max);
        this->get_parameter("vehicle_y_min", params_.vehicle_y_min);
        this->get_parameter("vehicle_y_max", params_.vehicle_y_max);
        this->get_parameter("vehicle_z_min", params_.vehicle_z_min);
        this->get_parameter("vehicle_z_max", params_.vehicle_z_max);
        
        RCLCPP_DEBUG(this->get_logger(), "Parameters loaded successfully");
    }

    void PclClip::validateParameters()
    {
        // 验证ROI参数有效性
        if (params_.roi_x_min >= params_.roi_x_max) {
            RCLCPP_WARN(this->get_logger(), "Invalid ROI X range [%.2f, %.2f], using defaults", 
                        params_.roi_x_min, params_.roi_x_max);
            params_.roi_x_min = 0.0;
            params_.roi_x_max = 10.0;
        }
        
        if (params_.roi_y_min >= params_.roi_y_max) {
            RCLCPP_WARN(this->get_logger(), "Invalid ROI Y range [%.2f, %.2f], using defaults", 
                        params_.roi_y_min, params_.roi_y_max);
            params_.roi_y_min = -5.0;
            params_.roi_y_max = 5.0;
        }
        
        if (params_.roi_z_min >= params_.roi_z_max) {
            RCLCPP_WARN(this->get_logger(), "Invalid ROI Z range [%.2f, %.2f], using defaults", 
                        params_.roi_z_min, params_.roi_z_max);
            params_.roi_z_min = -1.0;
            params_.roi_z_max = 10.0;
        }
        
        // 验证车辆区域参数有效性
        if (params_.vehicle_x_min >= params_.vehicle_x_max) {
            RCLCPP_WARN(this->get_logger(), "Invalid vehicle X range [%.2f, %.2f], using defaults", 
                        params_.vehicle_x_min, params_.vehicle_x_max);
            params_.vehicle_x_min = -1.2;
            params_.vehicle_x_max = 3.0;
        }
        
        if (params_.vehicle_y_min >= params_.vehicle_y_max) {
            RCLCPP_WARN(this->get_logger(), "Invalid vehicle Y range [%.2f, %.2f], using defaults", 
                        params_.vehicle_y_min, params_.vehicle_y_max);
            params_.vehicle_y_min = -1.0;
            params_.vehicle_y_max = 1.0;
        }
        
        if (params_.vehicle_z_min >= params_.vehicle_z_max) {
            RCLCPP_WARN(this->get_logger(), "Invalid vehicle Z range [%.2f, %.2f], using defaults", 
                        params_.vehicle_z_min, params_.vehicle_z_max);
            params_.vehicle_z_min = -0.5;
            params_.vehicle_z_max = 2.2;
        }
    }

    bool PclClip::isInRange(double value, double min, double max) const
    {
        return (value >= min) && (value <= max);
    }

    VPointCloud::Ptr PclClip::getPcl(const VPointCloud::ConstPtr& in) const
    {
        if (!in || in->points.empty()) {
            RCLCPP_WARN(this->get_logger(), "Empty input point cloud received");
            return nullptr;
        }
        
        VPointCloud::Ptr out(new VPointCloud);
        out->header = in->header;
        out->reserve(in->points.size());  // 预分配内存
        
        size_t filtered_count = 0;
        for (const auto& point : in->points) {
            if (isInRange(point.x, params_.roi_x_min, params_.roi_x_max) &&
                isInRange(point.y, params_.roi_y_min, params_.roi_y_max) &&
                isInRange(point.z, params_.roi_z_min, params_.roi_z_max)) {
            out->push_back(point);
            filtered_count++;
            }
        }
        
        out->resize(filtered_count);  // 调整到实际大小
        RCLCPP_DEBUG(this->get_logger(), "ROI filtering: %zu/%zu points kept", 
                    filtered_count, in->points.size());
        
        return out;
    }

    VPointCloud::Ptr PclClip::clipVehicle(const VPointCloud::ConstPtr& in) const
    {
        if (!in || in->points.empty()) {
            RCLCPP_WARN(this->get_logger(), "Empty input point cloud received");
            return nullptr;
        }
        
        VPointCloud::Ptr out(new VPointCloud);
        out->header = in->header;
        out->reserve(in->points.size());  // 预分配内存
        
        size_t filtered_count = 0;
        for (const auto& point : in->points) {
            // 如果点在车辆区域内，跳过（不加入输出）
            if (isInRange(point.x, params_.vehicle_x_min, params_.vehicle_x_max) &&
                isInRange(point.y, params_.vehicle_y_min, params_.vehicle_y_max) &&
                isInRange(point.z, params_.vehicle_z_min, params_.vehicle_z_max)) {
            // 点在车辆区域内，跳过
            } else {
            out->push_back(point);
            filtered_count++;
            }
        }
        
        out->resize(filtered_count);  // 调整到实际大小
        RCLCPP_DEBUG(this->get_logger(), "Vehicle clipping: %zu/%zu points kept", 
                    filtered_count, in->points.size());
        
        return out;
    }

}  // namespace percetion
