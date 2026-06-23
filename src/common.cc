/**
*
* Common functions and variables across all modes (mono/stereo, with or w/o imu)
*
*/

#include "common.h"

#include <cmath>

ORB_SLAM3::System* pSLAM;
ORB_SLAM3::System::eSensor sensor_type = ORB_SLAM3::System::NOT_SET;

std::string world_frame_id, cam_frame_id, imu_frame_id;
ros::Publisher pose_pub, odom_pub, kf_markers_pub;
ros::Publisher tracked_mappoints_pub, all_mappoints_pub;
ros::Publisher tracked_keypoints_pub;
image_transport::Publisher tracking_img_pub;

bool save_map_srv(orb_slam3_ros::SaveMap::Request &req, orb_slam3_ros::SaveMap::Response &res)
{
    res.success = pSLAM->SaveMap(req.name);

    if (res.success)
        ROS_INFO("Map was saved as %s.osa", req.name.c_str());
    else
        ROS_ERROR("Map could not be saved.");

    return res.success;
}

bool save_traj_srv(orb_slam3_ros::SaveMap::Request &req, orb_slam3_ros::SaveMap::Response &res)
{
    const string cam_traj_file = req.name + "_cam_traj.txt";
    const string kf_traj_file = req.name + "_kf_traj.txt";

    try {
        pSLAM->SaveTrajectoryEuRoC(cam_traj_file);
        pSLAM->SaveKeyFrameTrajectoryEuRoC(kf_traj_file);
        res.success = true;
    } catch (const std::exception &e) {
        std::cerr << e.what() << std::endl;
        res.success = false;
    } catch (...) {
        std::cerr << "Unknown exception" << std::endl;
        res.success = false;
    }

    if (!res.success)
        ROS_ERROR("Estimated trajectory could not be saved.");

    return res.success;
}

void setup_services(ros::NodeHandle &node_handler, std::string node_name)
{
    static ros::ServiceServer save_map_service =
        node_handler.advertiseService(node_name + "/save_map", save_map_srv);
    static ros::ServiceServer save_traj_service =
        node_handler.advertiseService(node_name + "/save_traj", save_traj_srv);
}

void setup_publishers(
    ros::NodeHandle &node_handler,
    image_transport::ImageTransport &image_transport,
    std::string node_name)
{
    pose_pub = node_handler.advertise<geometry_msgs::PoseStamped>(
        node_name + "/camera_pose", 1);
    tracked_mappoints_pub = node_handler.advertise<sensor_msgs::PointCloud2>(
        node_name + "/tracked_points", 1);
    tracked_keypoints_pub = node_handler.advertise<sensor_msgs::PointCloud2>(
        node_name + "/tracked_key_points", 1);
    all_mappoints_pub = node_handler.advertise<sensor_msgs::PointCloud2>(
        node_name + "/all_points", 1);
    tracking_img_pub = image_transport.advertise(
        node_name + "/tracking_image", 1);
    kf_markers_pub = node_handler.advertise<visualization_msgs::Marker>(
        node_name + "/kf_markers", 10);

    if (sensor_type == ORB_SLAM3::System::IMU_MONOCULAR ||
        sensor_type == ORB_SLAM3::System::IMU_STEREO ||
        sensor_type == ORB_SLAM3::System::IMU_RGBD)
    {
        odom_pub = node_handler.advertise<nav_msgs::Odometry>(
            node_name + "/body_odom", 1);
    }
}

void publish_topics(ros::Time msg_time, Eigen::Vector3f Wbb)
{
    Sophus::SE3f Twc = pSLAM->GetCamTwc();
    if (!Twc.matrix().allFinite())
        return;

    publish_camera_pose(Twc, msg_time);
    publish_tf_transform(Twc, world_frame_id, cam_frame_id, msg_time);
    publish_tracking_img(pSLAM->GetCurrentFrame(), msg_time);
    publish_keypoints(
        pSLAM->GetTrackedMapPoints(),
        pSLAM->GetTrackedKeyPoints(),
        msg_time);
    publish_tracked_points(pSLAM->GetTrackedMapPoints(), msg_time);
    publish_all_points(pSLAM->GetAllMapPoints(), msg_time);
    publish_kf_markers(pSLAM->GetAllKeyframePoses(), msg_time);

    if (sensor_type == ORB_SLAM3::System::IMU_MONOCULAR ||
        sensor_type == ORB_SLAM3::System::IMU_STEREO ||
        sensor_type == ORB_SLAM3::System::IMU_RGBD)
    {
        Sophus::SE3f Twb = pSLAM->GetImuTwb();
        Eigen::Vector3f Vwb = pSLAM->GetImuVwb();
        Sophus::Matrix3f Rwb = Twb.rotationMatrix();
        Eigen::Vector3f Wwb = Rwb * Wbb;

        publish_tf_transform(Twb, world_frame_id, imu_frame_id, msg_time);
        publish_body_odom(Twb, Vwb, Wwb, msg_time);
    }
}

void publish_body_odom(
    Sophus::SE3f Twb_SE3f,
    Eigen::Vector3f Vwb_E3f,
    Eigen::Vector3f ang_vel_body,
    ros::Time msg_time)
{
    nav_msgs::Odometry odom_msg;
    odom_msg.child_frame_id = imu_frame_id;
    odom_msg.header.frame_id = world_frame_id;
    odom_msg.header.stamp = msg_time;

    odom_msg.pose.pose.position.x = Twb_SE3f.translation().x();
    odom_msg.pose.pose.position.y = Twb_SE3f.translation().y();
    odom_msg.pose.pose.position.z = Twb_SE3f.translation().z();

    odom_msg.pose.pose.orientation.w = Twb_SE3f.unit_quaternion().coeffs().w();
    odom_msg.pose.pose.orientation.x = Twb_SE3f.unit_quaternion().coeffs().x();
    odom_msg.pose.pose.orientation.y = Twb_SE3f.unit_quaternion().coeffs().y();
    odom_msg.pose.pose.orientation.z = Twb_SE3f.unit_quaternion().coeffs().z();

    odom_msg.twist.twist.linear.x = Vwb_E3f.x();
    odom_msg.twist.twist.linear.y = Vwb_E3f.y();
    odom_msg.twist.twist.linear.z = Vwb_E3f.z();

    odom_msg.twist.twist.angular.x = ang_vel_body.x();
    odom_msg.twist.twist.angular.y = ang_vel_body.y();
    odom_msg.twist.twist.angular.z = ang_vel_body.z();

    odom_pub.publish(odom_msg);
}

void publish_camera_pose(Sophus::SE3f Twc_SE3f, ros::Time msg_time)
{
    geometry_msgs::PoseStamped pose_msg;
    pose_msg.header.frame_id = world_frame_id;
    pose_msg.header.stamp = msg_time;

    pose_msg.pose.position.x = Twc_SE3f.translation().x();
    pose_msg.pose.position.y = Twc_SE3f.translation().y();
    pose_msg.pose.position.z = Twc_SE3f.translation().z();

    pose_msg.pose.orientation.w = Twc_SE3f.unit_quaternion().coeffs().w();
    pose_msg.pose.orientation.x = Twc_SE3f.unit_quaternion().coeffs().x();
    pose_msg.pose.orientation.y = Twc_SE3f.unit_quaternion().coeffs().y();
    pose_msg.pose.orientation.z = Twc_SE3f.unit_quaternion().coeffs().z();

    pose_pub.publish(pose_msg);
}

void publish_tf_transform(
    Sophus::SE3f T_SE3f,
    string frame_id,
    string child_frame_id,
    ros::Time msg_time)
{
    tf::Transform tf_transform = SE3f_to_tfTransform(T_SE3f);
    static tf::TransformBroadcaster tf_broadcaster;
    tf_broadcaster.sendTransform(
        tf::StampedTransform(tf_transform, msg_time, frame_id, child_frame_id));
}

void publish_tracking_img(cv::Mat image, ros::Time msg_time)
{
    std_msgs::Header header;
    header.stamp = msg_time;
    header.frame_id = cam_frame_id;

    const sensor_msgs::ImagePtr rendered_image_msg =
        cv_bridge::CvImage(header, "bgr8", image).toImageMsg();
    tracking_img_pub.publish(rendered_image_msg);
}

void publish_keypoints(
    std::vector<ORB_SLAM3::MapPoint*> tracked_map_points,
    std::vector<cv::KeyPoint> tracked_keypoints,
    ros::Time msg_time)
{
    std::vector<cv::KeyPoint> final_keypoints;
    const size_t count = std::min(
        tracked_map_points.size(), tracked_keypoints.size());
    final_keypoints.reserve(count);

    for (size_t i = 0; i < count; i++)
    {
        if (tracked_map_points[i] && !tracked_map_points[i]->isBad())
            final_keypoints.push_back(tracked_keypoints[i]);
    }

    sensor_msgs::PointCloud2 cloud =
        keypoints_to_pointcloud(final_keypoints, msg_time);
    tracked_keypoints_pub.publish(cloud);
}

void publish_tracked_points(
    std::vector<ORB_SLAM3::MapPoint*> tracked_points,
    ros::Time msg_time)
{
    tracked_mappoints_pub.publish(
        mappoint_to_pointcloud(tracked_points, msg_time));
}

void publish_all_points(
    std::vector<ORB_SLAM3::MapPoint*> map_points,
    ros::Time msg_time)
{
    all_mappoints_pub.publish(
        mappoint_to_pointcloud(map_points, msg_time));
}

void publish_kf_markers(
    std::vector<Sophus::SE3f> keyframe_poses,
    ros::Time msg_time)
{
    if (keyframe_poses.empty())
        return;

    visualization_msgs::Marker markers;
    markers.header.frame_id = world_frame_id;
    markers.header.stamp = msg_time;
    markers.ns = "kf_markers";
    markers.id = 0;
    markers.type = visualization_msgs::Marker::SPHERE_LIST;
    markers.action = visualization_msgs::Marker::ADD;
    markers.pose.orientation.w = 1.0;
    markers.lifetime = ros::Duration();
    markers.scale.x = 0.05;
    markers.scale.y = 0.05;
    markers.scale.z = 0.05;
    markers.color.g = 1.0;
    markers.color.a = 1.0;
    markers.points.reserve(keyframe_poses.size());

    for (const Sophus::SE3f& pose : keyframe_poses)
    {
        geometry_msgs::Point marker;
        marker.x = pose.translation().x();
        marker.y = pose.translation().y();
        marker.z = pose.translation().z();
        markers.points.push_back(marker);
    }

    kf_markers_pub.publish(markers);
}

sensor_msgs::PointCloud2 keypoints_to_pointcloud(
    std::vector<cv::KeyPoint>& keypoints,
    ros::Time msg_time)
{
    const int num_channels = 3;
    sensor_msgs::PointCloud2 cloud;
    cloud.header.stamp = msg_time;
    // These are image pixel coordinates, not metric world points.
    cloud.header.frame_id = cam_frame_id;
    cloud.height = 1;
    cloud.width = keypoints.size();
    cloud.is_bigendian = false;
    cloud.is_dense = true;
    cloud.point_step = num_channels * sizeof(float);
    cloud.row_step = cloud.point_step * cloud.width;
    cloud.fields.resize(num_channels);

    const std::string channel_id[] = {"x", "y", "z"};
    for (int i = 0; i < num_channels; i++)
    {
        cloud.fields[i].name = channel_id[i];
        cloud.fields[i].offset = i * sizeof(float);
        cloud.fields[i].count = 1;
        cloud.fields[i].datatype = sensor_msgs::PointField::FLOAT32;
    }

    cloud.data.resize(cloud.row_step * cloud.height);
    unsigned char *cloud_data_ptr = cloud.data.data();
    for (unsigned int i = 0; i < cloud.width; i++)
    {
        const float data_array[num_channels] = {
            keypoints[i].pt.x,
            keypoints[i].pt.y,
            0.0f
        };
        memcpy(
            cloud_data_ptr + (i * cloud.point_step),
            data_array,
            num_channels * sizeof(float));
    }

    return cloud;
}

sensor_msgs::PointCloud2 mappoint_to_pointcloud(
    std::vector<ORB_SLAM3::MapPoint*> map_points,
    ros::Time msg_time)
{
    const int num_channels = 3;
    std::vector<Eigen::Vector3f> valid_points;
    valid_points.reserve(map_points.size());

    for (ORB_SLAM3::MapPoint* map_point : map_points)
    {
        if (!map_point || map_point->isBad())
            continue;

        const Eigen::Vector3f position = map_point->GetWorldPos();
        if (position.allFinite())
            valid_points.push_back(position);
    }

    sensor_msgs::PointCloud2 cloud;
    cloud.header.stamp = msg_time;
    cloud.header.frame_id = world_frame_id;
    cloud.height = 1;
    cloud.width = valid_points.size();
    cloud.is_bigendian = false;
    cloud.is_dense = true;
    cloud.point_step = num_channels * sizeof(float);
    cloud.row_step = cloud.point_step * cloud.width;
    cloud.fields.resize(num_channels);

    const std::string channel_id[] = {"x", "y", "z"};
    for (int i = 0; i < num_channels; i++)
    {
        cloud.fields[i].name = channel_id[i];
        cloud.fields[i].offset = i * sizeof(float);
        cloud.fields[i].count = 1;
        cloud.fields[i].datatype = sensor_msgs::PointField::FLOAT32;
    }

    cloud.data.resize(cloud.row_step * cloud.height);
    unsigned char *cloud_data_ptr = cloud.data.data();
    for (unsigned int i = 0; i < cloud.width; i++)
    {
        const float data_array[num_channels] = {
            valid_points[i].x(),
            valid_points[i].y(),
            valid_points[i].z()
        };
        memcpy(
            cloud_data_ptr + (i * cloud.point_step),
            data_array,
            num_channels * sizeof(float));
    }

    return cloud;
}

cv::Mat SE3f_to_cvMat(Sophus::SE3f T_SE3f)
{
    cv::Mat T_cvmat;
    Eigen::Matrix4f T_Eig3f = T_SE3f.matrix();
    cv::eigen2cv(T_Eig3f, T_cvmat);
    return T_cvmat;
}

tf::Transform SE3f_to_tfTransform(Sophus::SE3f T_SE3f)
{
    Eigen::Matrix3f R_mat = T_SE3f.rotationMatrix();
    Eigen::Vector3f t_vec = T_SE3f.translation();

    tf::Matrix3x3 R_tf(
        R_mat(0, 0), R_mat(0, 1), R_mat(0, 2),
        R_mat(1, 0), R_mat(1, 1), R_mat(1, 2),
        R_mat(2, 0), R_mat(2, 1), R_mat(2, 2));
    tf::Vector3 t_tf(t_vec(0), t_vec(1), t_vec(2));

    return tf::Transform(R_tf, t_tf);
}
