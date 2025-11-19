#include "lidar_perception.h"

using namespace std;
using namespace cv;
using namespace std::chrono_literals;

namespace lidar_perception {

    LidarPerception::LidarPerception() 
        : Node("lidar_perception_node"),
        clip_(this), 
        rm_(this), 
        cluster_(this) {
        
        // 初始化TF
        tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

        // 创建发布订阅
        pcl_subscriber_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
            "/front/rslidar_points", 10,
            std::bind(&LidarPerception::PclCallback, this, std::placeholders::_1));
        
        marker_pub_box_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/lidar_perception/marker_box", 10);
        marker_pub_tracinfo_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/lidar_perception/marker_info", 10);
        marker_pub_track_ = this->create_publisher<visualization_msgs::msg::MarkerArray>(
            "/lidar_perception/marker_track", 10);
        pub_pcl_cluster_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/lidar_perception/cluster_points", 10);
        pub_pcl_cliped_ = this->create_publisher<sensor_msgs::msg::PointCloud2>(
            "/lidar_perception/points", 10);

        max_marker_size_ = 0;
        picture_num_ = 0;

        object_builder_.reset(new apollo::perception::MinBoxObjectBuilder);

        timestamp_ = 0.0;
        seq_num_ = 0;
        
        // 注意：需要修改tracker的初始化以适配ROS2
        tracker_.reset(new apollo::perception::HmObjectTracker(this));
        tracker_->Init();

        RCLCPP_INFO(this->get_logger(), "Lidar Perception Node Initialized");
    }

    // void LidarPerception::PclCallback(const sensor_msgs::msg::PointCloud2::SharedPtr msg) {
    //     if (msg->data.size() > 0) {
    //         auto time_begin = this->now();
            
    //         // TF坐标变换
    //         geometry_msgs::msg::TransformStamped tf_front_base;
    //         try {
    //             tf_front_base = tf_buffer_->lookupTransform(
    //                 "vehicle", "front_lidar", tf2::TimePointZero);
    //         } catch (tf2::TransformException &ex) {
    //             RCLCPP_WARN(this->get_logger(), "TF transform failed: %s", ex.what());
    //             return;
    //         }

    //         // 转换点云格式
    //         VPointCloud::Ptr rec_point(new VPointCloud);
    //         pcl::fromROSMsg(*msg, *rec_point);
            
    //         VPointCloud::Ptr transformed_cloud(new VPointCloud);
    //         pcl_ros::transformPointCloud(*rec_point, *transformed_cloud, tf_front_base.transform);

    //         // 裁剪点云
    //         VPointCloud::Ptr cloud_rm_veh = clip_.Clip_vehicle(transformed_cloud);
            
    //         // 发布裁剪后的点云
    //         sensor_msgs::msg::PointCloud2 clipped_msg;
    //         pcl::toROSMsg(*cloud_rm_veh, clipped_msg);
    //         clipped_msg.header.stamp = this->now();
    //         clipped_msg.header.frame_id = "vehicle";
    //         pub_pcl_cliped_.publish(clipped_msg);

    //         VPointCloud::Ptr in = clip_.GetPcl(transformed_cloud);

    //         // 去除地面
    //         VPointCloud::Ptr points_rm = rm_.GetFilteredWithNearestNeighborVariance_new(in);

    //         // 聚类
    //         std::vector<pcl::PointIndices> clusters;
    //         cluster_.cluster_vector(points_rm, clusters);
    //         int counter = clusters.size();
    //         float intensity = 50.0;
    //         std::vector<VPointCloud::Ptr> points_vector;
            
    //         if (counter > 0) {
    //             points_vector.clear();
    //             for (int i = 0; i < counter; i++) {
    //                 VPointCloud::Ptr temp_cluster(new VPointCloud);
    //                 pcl::copyPointCloud(*points_rm, clusters[i], *temp_cluster);
    //                 int points_size = temp_cluster->size();
    //                 for (int j = 0; j < points_size; j++) {
    //                     temp_cluster->at(j).intensity = intensity;
    //                 }
    //                 intensity += 50;
    //                 points_vector.push_back(temp_cluster);
    //             }
    //         }
    //         RCLCPP_DEBUG(this->get_logger(), "Cluster done! Found %d clusters", counter);

    //         // 发布聚类点云
    //         VPointCloud::Ptr pcl_cluster_ptr(new VPointCloud);
    //         for (int i = 0; i < counter; i++) {
    //             *pcl_cluster_ptr += *points_vector[i];
    //         }
    //         sensor_msgs::msg::PointCloud2 cluster_msg;
    //         pcl::toROSMsg(*pcl_cluster_ptr, cluster_msg);
    //         cluster_msg.header.stamp = this->now();
    //         cluster_msg.header.frame_id = "vehicle";
    //         pub_pcl_cluster_.publish(cluster_msg);

    //         // 最小包围框
    //         std::vector<std::shared_ptr<apollo::perception::Object>> objects;
    //         for (int i = 0; i < counter; i++) {
    //             std::shared_ptr<apollo::perception::Object> out_obj(new apollo::perception::Object);
    //             out_obj->cloud = points_vector[i];
    //             objects.push_back(out_obj);
    //         }
            
    //         if (object_builder_ != nullptr) {
    //             apollo::perception::ObjectBuilderOptions object_builder_options;
    //             if (!object_builder_->Build(object_builder_options, &objects)) {
    //                 return;
    //             }
    //         }
    //         RCLCPP_DEBUG(this->get_logger(), "MinBox done!");

    //         // 跟踪器
    //         std::shared_ptr<apollo::perception::SensorObjects> out_sensor_objects(new apollo::perception::SensorObjects);
    //         if (objects.size() > 0) {
    //             const double kTimeStamp = this->now().seconds();
    //             timestamp_ = kTimeStamp;
    //             ++seq_num_;
                
    //             std::shared_ptr<Eigen::Matrix4d> velodyne_trans = std::make_shared<Eigen::Matrix4d>();
    //             *velodyne_trans << 1, 0, 0, 0,
    //                                 0, 1, 0, 0,
    //                                 0, 0, 1, 0,
    //                                 0, 0, 0, 1;
                                    
    //             out_sensor_objects->timestamp = timestamp_;
    //             out_sensor_objects->sensor2world_pose = *velodyne_trans;
    //             out_sensor_objects->seq_num = seq_num_;
                
    //             if (tracker_ != nullptr) {
    //                 apollo::perception::TrackerOptions tracker_options;
    //                 tracker_options.velodyne_trans = velodyne_trans;
    //                 if (!tracker_->Track(objects, timestamp_, tracker_options,
    //                                     &(out_sensor_objects->objects))) {
    //                     RCLCPP_ERROR(this->get_logger(), "Tracker running error!");
    //                 }
    //             }
    //             RCLCPP_DEBUG(this->get_logger(), "Tracked size = %zu", out_sensor_objects->objects.size());
    //         }
    //         RCLCPP_DEBUG(this->get_logger(), "Tracker done!");

    //         // 可视化标记
    //         if (out_sensor_objects->objects.size() > 0) {
    //             ClearAllMarker();
    //             visualization_msgs::msg::MarkerArray marker_array_box, marker_array_info, marker_array_track;

    //             visualization_msgs::msg::Marker line_strip;
    //             line_strip.header.frame_id = "vehicle";
    //             line_strip.header.stamp = this->now();
    //             line_strip.ns = "apollo::perception";
    //             line_strip.type = visualization_msgs::msg::Marker::LINE_STRIP;
    //             line_strip.scale.x = 0.01;
    //             line_strip.color.r = 0.0;
    //             line_strip.color.g = 1.0;
    //             line_strip.color.b = 0.0;
    //             line_strip.color.a = 1.0;
    //             line_strip.points.resize(5);
                
    //             int marker_id = 0;
    //             int trackerd_num = out_sensor_objects->objects.size();
                
    //             for (int i = 0; i < trackerd_num; i++) {
    //                 // 构建3D包围框的代码保持不变
    //                 // ... (与ROS1相同的可视化逻辑)
    //             }

    //             marker_pub_box_->publish(marker_array_box);
    //             marker_pub_tracinfo_->publish(marker_array_info);
    //             marker_pub_track_->publish(marker_array_track);
    //         }

    //         auto time_end = this->now();
    //         auto duration = (time_end - time_begin).seconds();
    //         RCLCPP_DEBUG(this->get_logger(), "All processing time = %f seconds", duration);
    //     }
    // }

    // void LidarPerception::PointsToPicture(const VPointCloud::ConstPtr &rec) {
    //     // 实现保持不变
    //     // ...
    // }

    // void LidarPerception::ClearAllMarker() {
    //     visualization_msgs::msg::MarkerArray clear_marker_array;
    //     visualization_msgs::msg::Marker dummy_marker;
    //     dummy_marker.action = visualization_msgs::msg::Marker::DELETEALL;
    //     clear_marker_array.markers.push_back(dummy_marker);
        
    //     marker_pub_box_->publish(clear_marker_array);
    //     marker_pub_tracinfo_->publish(clear_marker_array);
    //     marker_pub_track_->publish(clear_marker_array);
    // }

}  // namespace lidar_perception