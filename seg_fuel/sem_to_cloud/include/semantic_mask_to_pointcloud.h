#ifndef SRC_SEMANTIC_MASK_TO_POINTCLOUD_H
#define SRC_SEMANTIC_MASK_TO_POINTCLOUD_H

#include <ros/ros.h>
#include <ros/time.h>
#include <cv_bridge/cv_bridge.h>
#include <pcl/point_types.h>
#include <pcl/point_cloud.h>
#include <pcl_conversions/pcl_conversions.h>
#include <visualization_msgs/Marker.h>
#include <sensor_msgs/Image.h>
#include <sensor_msgs/CameraInfo.h>
#include <sensor_msgs/PointCloud2.h>
#include <geometry_msgs/Point32.h>
#include <nav_msgs/Odometry.h>
#include <Eigen/Dense>
#include <opencv2/opencv.hpp>
#include <printf.h>
#include <iostream>

class SemanticMaskToPointcloud {
public:
    SemanticMaskToPointcloud() : nh_(), camera_info_sub_(nh_.subscribe("/ddk/rgbd/rgb/camera_info", 1, &SemanticMaskToPointcloud::camera_info_callback, this)),
                                                           odom_sub_(nh_.subscribe("/state_ukf/odom", 1, &SemanticMaskToPointcloud::odom_callback, this)),
                                                           semantic_mask_sub_(nh_.subscribe("/sem_seg_image", 1, &SemanticMaskToPointcloud::semantic_mask_callback, this)),
                                                           depth_image_sub_(nh_.subscribe("/ddk/rgbd/depth/image_raw", 1, &SemanticMaskToPointcloud::depth_image_callback, this)),
                                                           pointcloud_pub_(nh_.advertise<sensor_msgs::PointCloud2>("/toi/sem_seg/pointcloud", 1)),
                                                           pointcloud_pose_pub_(nh_.advertise<visualization_msgs::Marker>("/toi/sem_seg/pointcloud_pose", 1))
    {
        cam02body_ << 0.0, 0.0, 1.0, 0.0,
                -1.0, 0.0, 0.0, 0.0,
                0.0, -1.0, 0.0, 0.0,
                0.0, 0.0, 0.0, 1.0;
    }

    ~SemanticMaskToPointcloud() {
    }

    void camera_info_callback(const sensor_msgs::CameraInfoConstPtr& msg);
    void semantic_mask_callback(const sensor_msgs::ImageConstPtr& msg);
    void depth_image_callback(const sensor_msgs::ImageConstPtr& msg);
    void odom_callback(const nav_msgs::OdometryConstPtr& msg);

    void generate_pointcloud();
    void calculate_pointcloud_pose(const pcl::PointXYZ& point);
    void visualization_marker_pose(const std::vector<pcl::PointXYZ>& points);
    void hsvToRgb(float h, float s, float v, float& r, float& g, float& b);

private:
    ros::NodeHandle nh_;
    ros::Subscriber odom_sub_;
    ros::Subscriber semantic_mask_sub_;
    ros::Subscriber depth_image_sub_;
    ros::Subscriber camera_info_sub_;
    ros::Publisher pointcloud_pub_;
    ros::Publisher pointcloud_pose_pub_;

    cv::Mat camera_info_;
    cv::Mat semantic_mask_;
    cv::Mat depth_image_;
    Eigen::Vector3d request_position_;
    Eigen::Matrix3d cam2world_rotation_;
    Eigen::Vector3d cam2world_position_;
    Eigen::Matrix4d cam02body_;
    int toi_pointcloud_cnt_; // target object of interest, toi
    pcl::PointXYZ centroid_point_; // 使用默认构造函数，坐标默认为 (0, 0, 0)
    std::vector<pcl::PointXYZ> toi_point_position_;
    int pointcloud_cnt_;
    double sum_x_, sum_y_, sum_z_;
    Eigen::Vector3d v1_, v2_;
    pcl::PointCloud<pcl::PointXYZ> pointcloud_;
    double dis_toi_to_center_;
};

#endif //SRC_SEMANTIC_MASK_TO_POINTCLOUD_H
