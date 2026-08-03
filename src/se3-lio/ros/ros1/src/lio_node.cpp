#include "lio_node.h"

#include "offline_bag_feed.hpp"

#include <iomanip>

namespace se3_lio::ros1_node {
LioNode::LioNode(ros::NodeHandle &nh, ros::NodeHandle &nh_private) : nh_(nh), pnh_(nh_private) {
    pnh_.param<std::string>("/imu_topic", imu_topic_, "/imu/data");
    pnh_.param<std::string>("/lidar_topic", lidar_topic_, "/lidar/points");

    std::string bag_path;
    const bool offline = lio_offline::getBagPath(nh, bag_path);
    if (!offline) {
        sub_imu_ = nh_.subscribe(imu_topic_, 1000, &LioNode::imuCallback, this);
        sub_lidar_ = nh_.subscribe(lidar_topic_, 1000, &LioNode::lidarCallback, this);
    }

    pnh_.param<double>("/sensors/imu/acc_cov", se3_lio_config_.acc_noise, 0.1);
    pnh_.param<double>("/sensors/imu/gyr_cov", se3_lio_config_.gyr_noise, 0.1);
    pnh_.param<double>("/sensors/imu/b_acc_cov", se3_lio_config_.bg_noise, 0.0001);
    pnh_.param<double>("/sensors/imu/b_gyr_cov", se3_lio_config_.ba_noise, 0.0001);

    pnh_.param<double>("/sensors/lidar/min_range", lidar_min_range_, 0.1);
    pnh_.param<double>("/sensors/lidar/range_cov", se3_lio_config_.lidar_range_noise, 0.001);
    pnh_.param<double>("/sensors/lidar/angle_cov", se3_lio_config_.lidar_angle_noise, 0.01);

    std::vector<double> lidar_extrinsic_t, lidar_extrinsic_q;
    pnh_.param<std::vector<double>>("/sensors/t_exts", lidar_extrinsic_t, {0.0, 0.0, 0.0});
    pnh_.param<std::vector<double>>("/sensors/q_exts", lidar_extrinsic_q, {1.0, 0.0, 0.0, 0.0});

    pnh_.param<double>("/downsample/resolution", se3_lio_config_.downsample_resolution, 0.5);
    pnh_.param<int>("/max_iter", se3_lio_config_.max_iter, 4);

    pnh_.param<double>("/voxel_map/resolution", se3_lio_config_.voxel_map_resolution, 1.0);
    pnh_.param<int>("/voxel_map/max_layer", se3_lio_config_.voxel_map_max_layer, 2);
    pnh_.param<std::vector<int>>("/voxel_map/layer_size", se3_lio_config_.voxel_map_layer_size,
                                 {5, 5, 5, 5, 5});
    pnh_.param<int>("/voxel_map/max_point_size", se3_lio_config_.voxel_map_max_point_size, 1000);
    pnh_.param<float>("/voxel_map/plane_threshold", se3_lio_config_.voxel_map_plane_thres, 0.01f);
    pnh_.param<bool>("/voxel_map/map_sliding_en", se3_lio_config_.voxel_map_sliding_en, false);
    pnh_.param<double>("/voxel_map/sliding_thresh", se3_lio_config_.voxel_map_sliding_thresh, 8.0);
    pnh_.param<int>("/voxel_map/half_map_size", se3_lio_config_.voxel_map_half_size, 50);

    lidar_extrinsic_.block<3, 1>(0, 3) =
        Eigen::Vector3d(lidar_extrinsic_t[0], lidar_extrinsic_t[1], lidar_extrinsic_t[2]);
    // q_exts: [w, x, y, z]
    Eigen::Quaterniond q_lidar_extrinsic(lidar_extrinsic_q[0], lidar_extrinsic_q[1],
                                         lidar_extrinsic_q[2], lidar_extrinsic_q[3]);
    lidar_extrinsic_.block<3, 3>(0, 0) = q_lidar_extrinsic.toRotationMatrix();
    std::cout << "LiDAR extrinsic: \n" << lidar_extrinsic_ << std::endl;

    se3_lio_pipeline_ = se3_lio::pipeline::SE3_LIO(se3_lio_config_);

    pub_odom_ = pnh_.advertise<nav_msgs::Odometry>("/local/odometry", 1000);
    pub_path_ = pnh_.advertise<nav_msgs::Path>("/local/path", 1000);
    pub_cloud_body_ =
        pnh_.advertise<sensor_msgs::PointCloud2>("/local/cloud_registered_body", 1000);
    pub_cloud_world_ =
        pnh_.advertise<sensor_msgs::PointCloud2>("/local/cloud_registered", 1000);
}

LioNode::~LioNode() {}

void LioNode::imuCallback(const IMU_MSG_TYPE &_msg) {
    mutex_.lock();
    imu_queue_.push(_msg);
    mutex_.unlock();
}

void LioNode::lidarCallback(const LIDAR_MSG_TYPE &_msg) {
    mutex_.lock();
    lidar_queue_.push(_msg);
    mutex_.unlock();
}

void LioNode::pubOdometry(ros::Publisher pub_odom,
                          const se3_lio::State &_state,
                          std::string frame_id,
                          std::string child_frame_id) {
    nav_msgs::Odometry odom_msg;
    odom_msg.header.stamp = ros::Time(_state.stamp);
    odom_msg.header.frame_id = frame_id;
    odom_msg.child_frame_id = child_frame_id;

    convertStateToROSOdomMsg(_state, odom_msg);

    pub_odom.publish(odom_msg);
}

void LioNode::pubPath(ros::Publisher pub_path, const se3_lio::State &_state, std::string frame_id) {
    geometry_msgs::PoseStamped pose_msg;
    pose_msg.header.stamp = ros::Time(_state.stamp);
    pose_msg.header.frame_id = frame_id;

    convertStateToROSPoseStampedMsg(_state, pose_msg);

    path_.header = pose_msg.header;
    path_.poses.push_back(pose_msg);

    pub_path.publish(path_);
}

void LioNode::pubCloud(ros::Publisher pub_cloud,
                       const se3_lio::LiDAR &_lidar,
                       std::string frame_id) {
    sensor_msgs::PointCloud2 cloud_msg;

    pcl::PointCloud<pcl::PointXYZI> pcl_cloud;
    pcl_cloud.reserve(_lidar.points.size());
    for (const auto &p : _lidar.points) {
        pcl::PointXYZI q;
        q.x = p.x;
        q.y = p.y;
        q.z = p.z;
        q.intensity = p.intensity;
        pcl_cloud.push_back(q);
    }
    pcl::toROSMsg(pcl_cloud, cloud_msg);

    cloud_msg.header.stamp = ros::Time(_lidar.header.timestamp);
    cloud_msg.header.frame_id = frame_id;

    pub_cloud.publish(cloud_msg);
}

void LioNode::pubCloudWorld(ros::Publisher pub_cloud,
                            const se3_lio::LiDAR &_lidar,
                            const se3_lio::State &_state,
                            std::string frame_id) {
    sensor_msgs::PointCloud2 cloud_msg;
    pcl::PointCloud<pcl::PointXYZI> pcl_cloud;
    pcl_cloud.reserve(_lidar.points.size());
    const Eigen::Matrix3d R = _state.rot();
    const Eigen::Vector3d t = _state.pos();
    for (const auto &p : _lidar.points) {
        Eigen::Vector3d pw = R * Eigen::Vector3d(p.x, p.y, p.z) + t;
        pcl::PointXYZI q;
        q.x = static_cast<float>(pw.x());
        q.y = static_cast<float>(pw.y());
        q.z = static_cast<float>(pw.z());
        q.intensity = p.intensity;
        pcl_cloud.push_back(q);
    }
    pcl::toROSMsg(pcl_cloud, cloud_msg);
    cloud_msg.header.stamp = ros::Time(_state.stamp);
    cloud_msg.header.frame_id = frame_id;
    pub_cloud.publish(cloud_msg);
}

void LioNode::broadcastTF(const se3_lio::State &_state,
                          std::string frame_id,
                          std::string child_frame_id) {
    static tf2_ros::TransformBroadcaster br;

    geometry_msgs::TransformStamped transformStamped;
    transformStamped.header.stamp = ros::Time(_state.stamp);
    transformStamped.header.frame_id = frame_id;
    transformStamped.child_frame_id = child_frame_id;

    convertStateToROSTFMsg(_state, transformStamped);

    br.sendTransform(transformStamped);
}

void LioNode::pushAllROSMessages() {
    mutex_.lock();
    synchronizer_.pause();
    while (!imu_queue_.empty()) {
        IMU imu = convertIMUMessage(imu_queue_.front());
        synchronizer_.addIMU(imu);
        imu_queue_.pop();
    }

    while (!lidar_queue_.empty()) {
#if defined(LIDAR_LIVOX)
        LiDAR lidar = convertLivoxMessage(lidar_queue_.front(), lidar_min_range_);
#elif defined(LIDAR_HESAI)
        LiDAR lidar = convertHesaiMessage(lidar_queue_.front(), lidar_min_range_);
#elif defined(LIDAR_VELODYNE)
        LiDAR lidar = convertVelodyneMessage(lidar_queue_.front(), lidar_min_range_);
#else  // LIDAR_OUSTER
        LiDAR lidar = convertOusterMessage(lidar_queue_.front(), lidar_min_range_);
#endif
        synchronizer_.addLiDAR(lidar);
        lidar_queue_.pop();
    }
    synchronizer_.resume();
    mutex_.unlock();
}

bool LioNode::processOneSyncedFrame() {
    MeasurementPtr synced_measurement = synchronizer_.getSyncedMeasurement();
    if (!synced_measurement || !synced_measurement->is_synced) return false;
    if (synced_measurement->imu.empty() || synced_measurement->lidar.points.empty()) return false;

    synced_measurement->lidar.points =
        transformPointCloud(synced_measurement->lidar.points, lidar_extrinsic_);

    std::sort(synced_measurement->lidar.points.begin(), synced_measurement->lidar.points.end(),
              [](const CustomPointType &a, const CustomPointType &b) {
                  return a.timestamp < b.timestamp;
              });

    const auto t0 = std::chrono::steady_clock::now();
    se3_lio_pipeline_.estimatePose(synced_measurement);
    const auto t1 = std::chrono::steady_clock::now();
    const double frame_ms =
        std::chrono::duration<double, std::milli>(t1 - t0).count();
    std::cout << "[Frame Time] " << frame_ms << " ms" << std::endl;

    se3_lio::State state = se3_lio_pipeline_.getState();

    // Publish dense undistorted cloud (raw_lidar), not the voxel-downsampled
    // points used for matching — matches FAST-LIO dense_publish_en behavior.
    const se3_lio::LiDAR &cloud_pub =
        synced_measurement->raw_lidar.points.empty() ? synced_measurement->lidar
                                                     : synced_measurement->raw_lidar;

    pubOdometry(pub_odom_, state, "map", "base_link");
    pubPath(pub_path_, state, "map");
    pubCloud(pub_cloud_body_, cloud_pub, "base_link");
    pubCloudWorld(pub_cloud_world_, cloud_pub, state, "map");
    broadcastTF(state, "map", "base_link");
    return true;
}

void LioNode::run() {
    ros::Rate rate(2000);

    while (ros::ok()) {
        ros::spinOnce();
        pushAllROSMessages();
        processOneSyncedFrame();
        rate.sleep();
    }
}

void LioNode::runOffline(const std::string &bag_path) {
    lio_offline::BagFeeder feeder;
#if defined(LIDAR_LIVOX)
    ROS_ERROR("Offline bag mode with Livox CustomMsg is not wired in this workspace build.");
    return;
#else
    if (!feeder.open(bag_path, lidar_topic_, imu_topic_)) {
        ROS_ERROR("Failed to open offline bag");
        return;
    }
    // Need IMUs after each scan for deskew (similar to DLIO).
    constexpr double kImuHorizonSec = 0.15;
    while (ros::ok() && !feeder.done()) {
        const bool got = feeder.feedUntilLidar(
            [this](const sensor_msgs::Imu::ConstPtr &m) { imuCallback(m); },
            [this](const sensor_msgs::PointCloud2::ConstPtr &m) { lidarCallback(m); },
            kImuHorizonSec);
        if (!got) break;
        pushAllROSMessages();
        // Drain any frames that became ready.
        while (processOneSyncedFrame()) {
        }
    }
    // Flush remaining synced frames after bag end.
    pushAllROSMessages();
    while (processOneSyncedFrame()) {
    }
    ROS_INFO("SE3-LIO offline bag finished");
#endif
}
}  // namespace se3_lio::ros1_node

int main(int argc, char **argv) {
    ros::init(argc, argv, "se3_lio");

    ros::NodeHandle nh;
    ros::NodeHandle nh_private("~");

    se3_lio::ros1_node::LioNode lio_node(nh, nh_private);

    std::string bag_path;
    if (lio_offline::getBagPath(nh, bag_path) || lio_offline::getBagPath(nh_private, bag_path)) {
        lio_node.runOffline(bag_path);
    } else {
        lio_node.run();
    }

    return 0;
}
