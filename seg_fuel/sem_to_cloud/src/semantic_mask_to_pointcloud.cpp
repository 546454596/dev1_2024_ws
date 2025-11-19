#include <semantic_mask_to_pointcloud.h>

void SemanticMaskToPointcloud::camera_info_callback(const sensor_msgs::CameraInfoConstPtr& msg)
{
    camera_info_ = cv::Mat(3, 3, CV_64F, (void*)msg->K.data());
}

void SemanticMaskToPointcloud::odom_callback(const nav_msgs::OdometryConstPtr& msg)
{
    request_position_ << msg->pose.pose.position.x, msg->pose.pose.position.y, msg->pose.pose.position.z;

    Eigen::Quaterniond q(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                         msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
    Eigen::Matrix3d R = q.toRotationMatrix();
    Eigen::Matrix4d pose_receive = Eigen::Matrix4d::Identity();
    Eigen::Matrix4d cam2world = Eigen::Matrix4d::Identity();
    pose_receive.block(0,0,3,3) = R;
    pose_receive(0,3) = request_position_[0];
    pose_receive(1,3) = request_position_[1];
    pose_receive(2,3) = request_position_[2];
    // translate pose from camera to world
    cam2world = pose_receive * cam02body_;

    cam2world_position_ << cam2world(0, 3), cam2world(1, 3), cam2world(2, 3);
    cam2world_rotation_ = cam2world.block(0,0,3,3);
}

void SemanticMaskToPointcloud::semantic_mask_callback(const sensor_msgs::ImageConstPtr& msg)
{
    try
    {
        // semantic_mask_ = cv_bridge::toCvShare(msg, "bgr8")->image;
        semantic_mask_ = cv_bridge::toCvCopy(msg, sensor_msgs::image_encodings::MONO8)->image;
        int mask_center_x = semantic_mask_.cols / 2;
        int mask_center_y = semantic_mask_.rows / 2;
        double toi_sum_x; // Default initialization is 0
        double toi_sum_y;
        int toi_cnt = 0; // Default initialization is 0
        double toi_center_x;
        double toi_center_y;
        for(int y=0; y<semantic_mask_.rows; ++y){
            for(int x=0; x<semantic_mask_.cols; ++x){
                if(semantic_mask_.at<uchar>(y,x) !=0){
                    toi_sum_x += x;
                    toi_sum_y += y;
                    toi_cnt++;
                }
            }
        }

        if(toi_cnt > 0){
            toi_center_x = toi_sum_x / toi_cnt;
            toi_center_y = toi_sum_y / toi_cnt;
        }
        dis_toi_to_center_ = std::sqrt(std::pow(toi_center_x - mask_center_x, 2) + std::pow(toi_center_y - mask_center_y, 2));
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("Failed to convert semantic mask image: %s", e.what());
    }
}

void SemanticMaskToPointcloud::depth_image_callback(const sensor_msgs::ImageConstPtr& msg)
{
    try
    {
        depth_image_ = cv_bridge::toCvShare(msg, "32FC1")->image;
    }
    catch (cv_bridge::Exception& e)
    {
        ROS_ERROR("Failed to convert depth image: %s", e.what());
    }

    if (camera_info_.empty() || semantic_mask_.empty() || depth_image_.empty())
    {
        return;
    }

    generate_pointcloud();
}

void SemanticMaskToPointcloud::generate_pointcloud()
{
    double fx = camera_info_.at<double>(0, 0);
    double fy = camera_info_.at<double>(1, 1);
    double cx = camera_info_.at<double>(0, 2);
    double cy = camera_info_.at<double>(1, 2);

    int height = semantic_mask_.rows;
    int width = semantic_mask_.cols;

    for(int v=0; v<height; v++){
        for(int u=0; u<width; u++){
            // 8-bit unsigned integer single channel image (grayscale image)
            if(semantic_mask_.at<uchar>(v, u) != 0){
                // printf("semantic_mask_ is: %d\n", semantic_mask_.at<uchar>(v, u));
                float depth_value = depth_image_.at<float>(v, u);
                // depth values within the range of 0.2 to 3 meters are valid
                if(0.3 < depth_value && depth_value < 3){
                    float X = (u - cx) * depth_value / fx;
                    float Y = (v - cy) * depth_value / fy;
                    float Z = depth_value;
                    Eigen::Vector3d position_camera(X, Y, Z);
                    Eigen::Vector3d position_world =  cam2world_rotation_ * position_camera + cam2world_position_;
                    pcl::PointXYZ point;
                    point.x = position_world[0];
                    point.y = position_world[1];
                    point.z = position_world[2];
                    if(0.8 < point.z && point.z < 2.2){
                        pointcloud_.push_back(point);
                        // toi point must be initializated when detecting next toi object
                        pointcloud_cnt_ ++;
                        calculate_pointcloud_pose(point);
                    }
                }
            }
        }
    }

    // too few point clouds and those too far from the center of mask image are considered invalid. Otherwise, errors will be caused
    if( pointcloud_cnt_ < 11000 || pointcloud_cnt_ > 50000 || dis_toi_to_center_ > 280) {
        // clear and initialization
        pointcloud_cnt_ = 0;
        sum_x_ = sum_y_ = sum_z_ = 0.0;
        centroid_point_.x = centroid_point_.y =centroid_point_.z = 0.0;
        return;
    }

    // publish target object of interest
    pointcloud_.width = pointcloud_.size();
    pointcloud_.height = 1;
    pointcloud_.is_dense = true;
    pointcloud_.header.seq += 1;
    pointcloud_.header.stamp = static_cast<uint64_t>(ros::Time::now().toSec());
    pointcloud_.header.frame_id = "world";
    sensor_msgs::PointCloud2 pointCloudMsg;
    pcl::toROSMsg(pointcloud_, pointCloudMsg);
    pointcloud_pub_.publish(pointCloudMsg);

    // calculate the position of toi's point cloud in world frame
    centroid_point_.x = sum_x_ / pointcloud_cnt_;
    centroid_point_.y = sum_y_ / pointcloud_cnt_;
    centroid_point_.z = sum_z_ / pointcloud_cnt_;
    // calculate only one valid position for toi and publish all toi's position
    v1_ << centroid_point_.x, centroid_point_.y, centroid_point_.z;
    if(toi_point_position_.empty()){
        toi_point_position_.push_back(centroid_point_);
    }
    else{
        // to avoid illegal access to storage content
        for(auto it=toi_point_position_.begin(); it!=toi_point_position_.end(); ){
            v2_ << it->x, it->y, it->z;
            if((v1_ - v2_).norm() < 1){
                // prefer to choose the original point position of toi
                centroid_point_.x = v1_[0]*0.2 + v2_[0]*0.8;
                centroid_point_.y = v1_[1]*0.2 + v2_[1]*0.8;
                centroid_point_.z = v1_[2]*0.2 + v2_[2]*0.8;
                it = toi_point_position_.erase(it);
            }
            else
                ++it;
        }
        toi_point_position_.push_back(centroid_point_);

    }
    toi_pointcloud_cnt_ = toi_point_position_.size();
    ROS_INFO_STREAM("num of toi point cloud is: " << toi_pointcloud_cnt_);
    visualization_marker_pose(toi_point_position_);
    // clear and initialization
    pointcloud_.clear();
    pointcloud_cnt_ = 0;
    sum_x_ = sum_y_ = sum_z_ = 0.0;
    centroid_point_.x = centroid_point_.y =centroid_point_.z = 0.0;
}

void SemanticMaskToPointcloud::calculate_pointcloud_pose(const pcl::PointXYZ& point)
{
    sum_x_ += point.x;
    sum_y_ += point.y;
    sum_z_ += point.z;
}

void SemanticMaskToPointcloud::visualization_marker_pose(const std::vector<pcl::PointXYZ>& points)
{
    visualization_msgs::Marker marker;
    marker.header.frame_id = "world";
    marker.ns = "toi_pointcloud_pose";
    marker.type = visualization_msgs::Marker::SPHERE;
    marker.action = visualization_msgs::Marker::ADD;
    marker.scale.x = 0.5;
    marker.scale.y = 0.5;
    marker.scale.z = 0.5;

//    float hue_increment = 1.0 / points.size(); // 每个点之间的色相增量
    float hue_increment = 1.0/10;
    float saturation = 1.0;
    float value = 1.0;

    for(size_t i=0; i < points.size(); ++i)
    {
        marker.header.stamp = ros::Time::now();
        marker.id = i;

        marker.pose.position.x = points[i].x;
        marker.pose.position.y = points[i].y;
        marker.pose.position.z = points[i].z;

        float hue = i * hue_increment;
        float r, g, b;
        hsvToRgb(hue, saturation, value, r, g, b);
        marker.color.r = r;
        marker.color.g = g;
        marker.color.b = b;
        marker.color.a = 1.0;

        pointcloud_pose_pub_.publish(marker);
    }
}

void SemanticMaskToPointcloud::hsvToRgb(float h, float s, float v, float &r, float &g, float &b)
{
    int i = floor(h * 6);
    float f = h * 6 - i;
    float p = v * (1 - s);
    float q = v * (1 - f * s);
    float t = v * (1 - (1 - f) * s);

    switch(i % 6){
        case 0: r = v, g = t, b = p; break;
        case 1: r = q, g = v, b = p; break;
        case 2: r = p, g = v, b = t; break;
        case 3: r = p, g = q, b = v; break;
        case 4: r = t, g = p, b = v; break;
        case 5: r = v, g = p, b = q; break;
    }
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "semantic_mask_to_pointcloud");
    SemanticMaskToPointcloud node;
    ros::spin();
    return 0;
}