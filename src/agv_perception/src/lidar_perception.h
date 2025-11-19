#ifndef LIDAR_PERCEPTION_H_
#define LIDAR_PERCEPTION_H_

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/u_int32.hpp>
#include <std_msgs/msg/float32.hpp>
#include <std_msgs/msg/float64_multi_array.hpp>
#include <tf2_ros/transform_listener.h>
#include <tf2_ros/buffer.h>
#include <tf2_sensor_msgs/tf2_sensor_msgs.hpp>
// #include <pcl_conversions/pcl_conversions.hpp>
// #include <visualization_msgs/msg/marker.hpp>
// #include <visualization_msgs/msg/marker_array.hpp>
// #include <geometry_msgs/msg/pose2_d.hpp>
// #include <sensor_msgs/msg/point_cloud2.hpp>

#include <opencv2/core.hpp>
#include <opencv2/highgui/highgui.hpp>
#include <math.h>
#include <sstream>
#include <memory>
#include <chrono>

#include "types.h"
#include "pcl_clip/pcl_clip.h"
#include "remove_ground/remove_ground.h"
#include "cluster/region_growing_segmentation.h"
#include "cluster/EuclideanCluster.h"
#include "cluster/dbscan.h"
#include "min_box/min_box.h"
#include "hm_tracker/hm_tracker.h"
#include "lidar_perception/msg/object.hpp"

namespace lidar_perception {
    class LidarPerception : public rclcpp::Node {
    public:
        LidarPerception();
        ~LidarPerception() = default;

    private:
        void PclCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg);
        void PointsToPicture(const VPointCloud::ConstPtr &rec);
        void ClearAllMarker();

        rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr pcl_subscriber_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_box_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_tracinfo_;
        rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_track_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_pcl_cluster_;
        rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_pcl_cliped_;

        std::shared_ptr<tf2_ros::TransformListener> tf_listener_{nullptr};
        std::unique_ptr<tf2_ros::Buffer> tf_buffer_;

        int max_marker_size_;
        int picture_num_;

        bool is_using_path_roi_ = true;
        double speed_;
        double steer_;
        double wheelbase_ = 2.84;
        double front_overhang_ = 1.1;
        double vehicle_x_ = 0.0;
        double vehicle_y_ = 0.0;
        double vehicle_theta_ = 0.0;

        pcl_clip::PclClip clip_;
        remove_ground::RemoveGround rm_;
        cluster::euclidean_cluster cluster_;
        std::unique_ptr<apollo::perception::MinBoxObjectBuilder> object_builder_;
        std::unique_ptr<apollo::perception::HmObjectTracker> tracker_;
        double timestamp_;
        apollo::perception::SeqId seq_num_;
    };
}  // namespace lidar_perception

#endif