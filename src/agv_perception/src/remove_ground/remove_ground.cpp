#include "remove_ground.h"
#include <rclcpp/logger.hpp>
#include <rclcpp/parameter.hpp>
#include <limits>
#include <vector>
#include <algorithm>

namespace perception
{
RemoveGround::RemoveGround(rclcpp::Node* parent_node) 
    : parent_node_(parent_node)
{
  RCLCPP_INFO(parent_node_->get_logger(), "Initializing Remove Ground");
  
  declareParameters();
  loadParameters();
  
  RCLCPP_INFO(parent_node_->get_logger(), "Remove Ground initialized successfully");
}

void RemoveGround::declareParameters()
{
  // 使用父节点的参数声明
  parent_node_->declare_parameter<int>("KWindowRows", 3);
  parent_node_->declare_parameter<int>("KWindowCols", 3);
  parent_node_->declare_parameter<double>("grid_width", 0.1);
  parent_node_->declare_parameter<double>("grid_length", 0.2);
  parent_node_->declare_parameter<double>("max_ground_height_threshold", 1.0);
  parent_node_->declare_parameter<double>("covariance_threshold", 0.05);
  parent_node_->declare_parameter<double>("height_of_hole", -0.1);
  parent_node_->declare_parameter<double>("min_dis_neighbour_points_threshold", 0.5);
  parent_node_->declare_parameter<int>("min_num_neighbour_points_threshold", 2);
}

void RemoveGround::loadParameters()
{
  // 使用父节点的参数获取
  parent_node_->get_parameter("KWindowRows", KWindowRows);
  parent_node_->get_parameter("KWindowCols", KWindowCols);
  parent_node_->get_parameter("grid_width", grid_width_);
  parent_node_->get_parameter("grid_length", grid_length_);
  parent_node_->get_parameter("max_ground_height_threshold", max_ground_height_threshold_);
  parent_node_->get_parameter("covariance_threshold", covariance_threshold_);
  parent_node_->get_parameter("height_of_hole", height_of_hole_);
  parent_node_->get_parameter("min_dis_neighbour_points_threshold", min_dis_neighbour_points_threshold_);
  parent_node_->get_parameter("min_num_neighbour_points_threshold", min_num_neighbour_points_threshold_);
  
  RCLCPP_DEBUG(parent_node_->get_logger(), "Parameters loaded: KWindowRows=%d, KWindowCols=%d", 
               KWindowRows, KWindowCols);
}

VPointCloud::Ptr RemoveGround::GetFilteredPclWithGrid(VPointCloud::Ptr raw_pcl_)
{
    if(raw_pcl_->points.empty())
    {
        RCLCPP_WARN(parent_node_->get_logger(), "Empty point cloud received");
        return nullptr;
    }

    float x_min = std::numeric_limits<float>::max();
    float y_min = std::numeric_limits<float>::max();
    float x_max = -std::numeric_limits<float>::max();
    float y_max = -std::numeric_limits<float>::max();
    
    for (const VPoint &p : raw_pcl_->points) 
    {
        if (std::isfinite(p.x)) {
            x_max = std::max(p.x, x_max);
            y_max = std::max(p.y, y_max);
            x_min = std::min(p.x, x_min);
            y_min = std::min(p.y, y_min);
        }
    }
    
    if ((x_max <= x_min) || (y_max <= y_min))
    {
        RCLCPP_WARN(parent_node_->get_logger(), "Invalid point cloud bounds");
        return nullptr;
    }

    const size_t grid_cols = static_cast<size_t>(ceil((x_max - x_min) / grid_length_));
    const size_t grid_rows = static_cast<size_t>(ceil((y_max - y_min) / grid_width_));
    
    // 使用vector替代VLA
    std::vector<std::vector<double>> height(grid_cols, std::vector<double>(grid_rows, 0.0));
    std::vector<std::vector<double>> height2(grid_cols, std::vector<double>(grid_rows, 0.0));
    std::vector<std::vector<bool>> is_obstacle(grid_cols, std::vector<bool>(grid_rows, false));
    std::vector<std::vector<size_t>> points_count(grid_cols, std::vector<size_t>(grid_rows, 0));
    
    RCLCPP_DEBUG(parent_node_->get_logger(), "Grid size: %zux%zu", grid_cols, grid_rows);
    
    VPointCloud::Ptr out(new VPointCloud);
    
    // 第一遍：统计每个网格的高度信息
    for (const VPoint &p : raw_pcl_->points)
    {
        if (p.z < max_ground_height_threshold_ && std::isfinite(p.x))
        {
            size_t col_idx = static_cast<size_t>(floor((p.x - x_min) / grid_length_));
            size_t row_idx = static_cast<size_t>(floor((p.y - y_min) / grid_width_));
            
            if (col_idx < grid_cols && row_idx < grid_rows) {
                height[col_idx][row_idx] += p.z;
                height2[col_idx][row_idx] += p.z * p.z;
                ++points_count[col_idx][row_idx];
            }
        }
        else
        {
            // 高于阈值的点直接视为障碍物
            out->push_back(p);
        }
    }
    
    // 第二遍：计算方差并判断是否为障碍物
    for (size_t i = 0; i < grid_cols; ++i)
    {
        for (size_t j = 0; j < grid_rows; ++j)
        {
            if (points_count[i][j] > 3)
            {
                double mean_z = height[i][j] / points_count[i][j];
                double variance = (height2[i][j] / points_count[i][j]) - (mean_z * mean_z);
                if (variance > covariance_threshold_ * covariance_threshold_) 
                {
                    is_obstacle[i][j] = true;
                }
            }
        }
    }
    
    // 第三遍：收集障碍物点
    for (const VPoint &p : raw_pcl_->points)
    {
        if (p.z < max_ground_height_threshold_ && std::isfinite(p.x))
        {
            size_t col_idx = static_cast<size_t>(floor((p.x - x_min) / grid_length_));
            size_t row_idx = static_cast<size_t>(floor((p.y - y_min) / grid_width_));
            
            if (col_idx < grid_cols && row_idx < grid_rows && is_obstacle[col_idx][row_idx])
            {
                out->push_back(p);
            }
        }
    }
    
    out->height = 1;
    out->width = out->points.size();
    
    RCLCPP_DEBUG(parent_node_->get_logger(), "Grid filtering: %zu/%zu points kept", 
                 out->points.size(), raw_pcl_->points.size());
    return out;
}

VPointCloud::Ptr RemoveGround::GetFilteredWithNearestNeighborVariance(VPointCloud::Ptr raw_pcl_)
{
    const size_t pcl_size = raw_pcl_->points.size();
    if(pcl_size == 0)
    {
        RCLCPP_WARN(parent_node_->get_logger(), "Empty point cloud received");
        return nullptr;
    }

    std::vector<bool> obstacle_flag(pcl_size, false);
    
    for(size_t i = 0; i < pcl_size; i++)
    {
        const VPoint &p_1 = raw_pcl_->points[i];
        if (!std::isfinite(p_1.x)) continue;
        
        double sum_z = p_1.z;
        double sum_zz = X2(p_1.z);
        size_t neighbor_number = 0;
        
        for(size_t j = 0; j < pcl_size; j++)
        {
            if(j == i) continue;
            
            const VPoint &p_2 = raw_pcl_->points[j];
            if (!std::isfinite(p_2.x)) continue;
            
            double dis2 = X2(p_1.x - p_2.x) + X2(p_1.y - p_2.y);
            if (dis2 < X2(min_dis_neighbour_points_threshold_))
            {
                sum_z += p_2.z;
                sum_zz += X2(p_2.z);
                neighbor_number++;
            }
        }
        
        if(neighbor_number > 0)
        {
            double mean_z = sum_z / (neighbor_number + 1);  // 包括当前点
            double cov = sum_zz / (neighbor_number + 1) - mean_z * mean_z;
            if (cov > covariance_threshold_ * covariance_threshold_) 
                obstacle_flag[i] = true;
        }
    }
    
    VPointCloud::Ptr out(new VPointCloud);
    for(size_t k = 0; k < pcl_size; k++)
    {
        const VPoint &p = raw_pcl_->points[k];
        if (!std::isfinite(p.x)) continue;
        
        if (p.z < max_ground_height_threshold_)
        {
            if(obstacle_flag[k]) 
                out->push_back(p);
        }
        else
        {
            out->push_back(p);
        }
    }
    
    RCLCPP_DEBUG(parent_node_->get_logger(), "Nearest neighbor variance filtering: %zu/%zu points kept", 
                 out->points.size(), pcl_size);
    return out;
}

VPointCloud::Ptr RemoveGround::GetFilteredWithNearestNeighborVariance_new(VPointCloud::Ptr raw_pcl_)
{
    if(raw_pcl_->points.empty())
    {
        RCLCPP_WARN(parent_node_->get_logger(), "Empty point cloud received for KNN filtering");
        return nullptr;
    }

    // step1: 将z坐标高于阈值的点全部视为障碍物
    VPointCloud::Ptr obs(new VPointCloud);
    VPointCloud::Ptr suspect_ground(new VPointCloud);
    
    for(const auto& p : raw_pcl_->points)
    {
        if(!std::isfinite(p.x)) continue;
        
        if(p.z > max_ground_height_threshold_)
        {
            obs->points.push_back(p);
        }
        else
        {
            suspect_ground->points.push_back(p);
        } 
    }
    
    // step2: 建立kdtree，对每个点进行半径查询，并计算方差
    if (!suspect_ground->points.empty()) {
        pcl::KdTreeFLANN<VPoint> kdtree;
        kdtree.setInputCloud(suspect_ground);
        
        for(const auto& p : suspect_ground->points)
        {
            std::vector<int> pointIdxRadiusSearch;
            std::vector<float> pointRadiusSquaredDistance;
            
            int neighbor_size = kdtree.radiusSearch(p, min_dis_neighbour_points_threshold_, 
                                                   pointIdxRadiusSearch, pointRadiusSquaredDistance);
            if(neighbor_size > 0)
            {
                double sum_z = p.z;
                double sum_zz = X2(p.z);
                
                for(int i = 0; i < neighbor_size; i++)
                {
                    sum_z += suspect_ground->points[pointIdxRadiusSearch[i]].z;
                    sum_zz += X2(suspect_ground->points[pointIdxRadiusSearch[i]].z);
                }
                
                double mean_z = sum_z / (neighbor_size + 1);  // 包括当前点
                double cov = sum_zz / (neighbor_size + 1) - mean_z * mean_z;
                
                if(cov > covariance_threshold_ * covariance_threshold_) 
                    obs->points.push_back(p);
            }
        }
    }

    RCLCPP_DEBUG(parent_node_->get_logger(), "KNN variance filtering: %zu obstacles found", 
                 obs->points.size());
    return obs;
}

void RemoveGround::RemoveIsolatedPoints(VPointCloud::Ptr &raw_pcl_) 
{
    if (raw_pcl_->empty()) 
    {
        RCLCPP_WARN(parent_node_->get_logger(), "Empty point cloud for isolated points removal");
        return;
    }

    const size_t pcl_size = raw_pcl_->size();
    std::vector<size_t> neighbour_count(pcl_size, 0);
    
    for (size_t i = 0; i < pcl_size; ++i) 
    {
        VPoint &p_1 = raw_pcl_->points[i];
        if (!std::isfinite(p_1.x)) continue;
        
        if (neighbour_count[i] < static_cast<size_t>(min_num_neighbour_points_threshold_)) 
        {
            for (size_t j = i + 1; j < pcl_size; ++j) 
            {
                const VPoint &p_2 = raw_pcl_->points[j];
                if (!std::isfinite(p_2.x)) continue;
                
                double dis2 = X2(p_1.x - p_2.x) + X2(p_1.y - p_2.y);
                if (dis2 < X2(min_dis_neighbour_points_threshold_)) 
                {
                    ++neighbour_count[i];
                    ++neighbour_count[j];
                    if (neighbour_count[i] >= static_cast<size_t>(min_num_neighbour_points_threshold_)) 
                    {
                        break;
                    }
                }
            }
        }
    }
    
    size_t removed_count = 0;
    for (size_t i = 0; i < pcl_size; ++i) 
    {
        if (neighbour_count[i] < static_cast<size_t>(min_num_neighbour_points_threshold_)) 
        {
            VPoint &p = raw_pcl_->points[i];
            if (std::isfinite(p.x)) {
                p.x = NAN;
                p.y = NAN;
                p.z = NAN;
                removed_count++;
            }
        }
    }
    
    RCLCPP_DEBUG(parent_node_->get_logger(), "Removed %zu isolated points", removed_count);
}

}  // namespace perception