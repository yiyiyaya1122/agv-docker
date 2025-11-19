#ifndef REMOVE_GROUND_H
#define REMOVE_GROUND_H

#include <cmath>
#include <rclcpp/rclcpp.hpp>
#include <eigen3/Eigen/Geometry>
#include <pcl/kdtree/kdtree_flann.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include "types.h"

namespace perception
{
class RemoveGround
{
public:
  explicit RemoveGround(rclcpp::Node* parent_node);
  ~RemoveGround() = default;
  
  // 禁用拷贝和赋值
  RemoveGround(const RemoveGround&) = delete;
  RemoveGround& operator=(const RemoveGround&) = delete;
  
  void RemoveIsolatedPoints(VPointCloud::Ptr &raw_pcl_);
  VPointCloud::Ptr GetFilteredPclWithGrid(VPointCloud::Ptr raw_pcl_);
  VPointCloud::Ptr GetFilteredWithNearestNeighborVariance(VPointCloud::Ptr raw_pcl_);
  VPointCloud::Ptr GetFilteredWithNearestNeighborVariance_new(VPointCloud::Ptr raw_pcl_);

  rclcpp::Logger getLogger() { return parent_node_->get_logger(); }

private:
  void declareParameters();
  void loadParameters();
  
  rclcpp::Node* parent_node_;
  int KWindowRows;
  int KWindowCols;
  double height_of_hole_;
  double covariance_threshold_;
  double grid_length_;  // grid size in x
  double grid_width_;   // grid size in y
  double max_ground_height_threshold_;
  double min_dis_neighbour_points_threshold_;
  int min_num_neighbour_points_threshold_;
  
  template <typename T>
  T X2(const T &x) { return x * x; }
};
}  // namespace perception

#endif