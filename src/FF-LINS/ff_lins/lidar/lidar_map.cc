/*
 * FF-LINS: A Consistent Frame-to-Frame Solid-State-LiDAR-Inertial State Estimator
 *
 * Copyright (C) 2023 i2Nav Group, Wuhan University
 *
 *     Author : Hailiang Tang
 *    Contact : thl@whu.edu.cn
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <https://www.gnu.org/licenses/>.
 */

#include "lidar/lidar_map.h"

#include "common/logging.h"
#include "common/misc.h"
#include "common/rotation.h"
#include "common/timecost.h"

#include <tbb/tbb.h>
#include <yaml-cpp/yaml.h>

#include <pcl/io/pcd_io.h>

#include <Eigen/Dense>

#include <algorithm>
#include <atomic>
#include <cmath>
#include <filesystem>
#include <iterator>
#include <limits>
#include <numeric>
#include <random>
#include <unordered_set>
#include <vector>

namespace lidar {

LidarMap::LidarMap(const string &configfile, const string &outputpath) {
    // 加载配置
    YAML::Node config;
    std::vector<double> vecdata;
    config = YAML::LoadFile(configfile);

    point_to_plane_std_ = config["optimizer"]["optimize_point_to_plane_std"].as<double>();
    window_size_        = config["optimizer"]["optimize_window_size"].as<size_t>();
    if (config["optimizer"]["use_lidar_ba"]) {
        use_lidar_ba_ = config["optimizer"]["use_lidar_ba"].as<bool>();
    }
    if (config["optimizer"]["use_pairwise_lidar_factor"]) {
        use_pairwise_lidar_factor_ = config["optimizer"]["use_pairwise_lidar_factor"].as<bool>();
    }
    if (config["optimizer"]["ba_min_adaptive_std"]) {
        ba_min_adaptive_std_ = config["optimizer"]["ba_min_adaptive_std"].as<double>();
    }
    if (config["optimizer"]["ba_neighbor_index"]) {
        ba_neighbor_index_ = config["optimizer"]["ba_neighbor_index"].as<int>();
    }
    if (config["optimizer"]["ba_residual_mode"]) {
        try {
            ba_residual_mode_ = config["optimizer"]["ba_residual_mode"].as<int>();
        } catch (...) {
            const auto s = config["optimizer"]["ba_residual_mode"].as<std::string>();
            if (s == "gamma" || s == "Gamma") {
                ba_residual_mode_ = 0;
            } else if (s == "sqrt_gamma" || s == "SqrtGamma") {
                ba_residual_mode_ = 1;
            } else if (s == "stacked_eps" || s == "StackedEps" || s == "eps") {
                ba_residual_mode_ = 2;
            } else {
                ba_residual_mode_ = 0;
            }
        }
    }
    if (config["optimizer"]["ba_marginalize"]) {
        ba_marginalize_ = config["optimizer"]["ba_marginalize"].as<bool>();
    }
    if (config["optimizer"]["ba_complement_pairwise"]) {
        ba_complement_pairwise_ = config["optimizer"]["ba_complement_pairwise"].as<bool>();
    }
    if (config["optimizer"]["ba_assoc_pose_refine"]) {
        ba_assoc_pose_refine_ = config["optimizer"]["ba_assoc_pose_refine"].as<bool>();
    }
    if (config["optimizer"]["ba_floor_std_scale"]) {
        ba_floor_std_scale_ = config["optimizer"]["ba_floor_std_scale"].as<double>();
    }
    if (config["optimizer"]["ba_floor_nz_thresh"]) {
        ba_floor_nz_thresh_ = config["optimizer"]["ba_floor_nz_thresh"].as<double>();
    }
    if (config["optimizer"]["ba_floor_omega_thresh"]) {
        ba_floor_omega_thresh_ = config["optimizer"]["ba_floor_omega_thresh"].as<double>();
    }

    // 点云处理参数

    downsample_size_              = config["lidar"]["downsample_size"].as<double>();
    lidar_frame_rate_             = config["lidar"]["frame_rate"].as<double>();
    plane_estimation_threshold_   = config["lidar"]["plane_estimation_threshold"].as<double>();
    minimum_keyframe_translation_ = config["lidar"]["minimum_keyframe_translation"].as<double>();
    if (config["lidar"]["minimum_keyframe_rotation_deg"]) {
        minimum_keyframe_rotation_ =
            config["lidar"]["minimum_keyframe_rotation_deg"].as<double>() * D2R;
    }
    if (config["lidar"]["ba_kf_rot_omega_thresh"]) {
        ba_kf_rot_omega_thresh_ = config["lidar"]["ba_kf_rot_omega_thresh"].as<double>();
    }
    if (config["lidar"]["ba_kf_rot_high_omega_deg"]) {
        ba_kf_rot_high_omega_deg_ = config["lidar"]["ba_kf_rot_high_omega_deg"].as<double>();
    }
    point_filter_num_ = config["lidar"]["point_filter_num"].as<int>();
    is_save_pointcloud_           = config["lidar"]["is_save_pointcloud"].as<bool>();
    if (is_save_pointcloud_) {
        pcd_file_ = outputpath + "/lins_map.pcd";

        saved_pointcloud_ = PointCloudPtr(new PointCloud);

        frame_pcd_path_ = outputpath + "/PointClouds";
        std::filesystem::create_directory(frame_pcd_path_);
        frame_pcd_path_ += "/pcd";
        std::filesystem::create_directory(frame_pcd_path_);

        lidar_pose_saver_ = std::make_shared<FileSaver>(outputpath + "/PointClouds/lidar_pose.csv", 8, FileSaver::TEXT);
        pose_saver_       = std::make_shared<FileSaver>(outputpath + "/PointClouds/pose.json", 7, FileSaver::TEXT);
    }

    // 体素滤波降采样
    downsample_filter_.setLeafSize(downsample_size_, downsample_size_, downsample_size_);
    lidar_frame_dt_ = 1.0 / lidar_frame_rate_;

    LOGI << "Lidar mapping is constructed";
}

bool LidarMap::keyframeSelection(LidarFrame::Ptr frame) {
    auto last_keyframe = keyframes_.back();

    // 关键帧选择: 时间, 平移, 旋转, 覆盖率
    stat_keyframe_interval_    = frame->stamp() - last_keyframe->stamp();
    stat_keyframe_translation_ = (frame->pose().t - last_keyframe->pose().t).norm();
    Eigen::AngleAxisd angleaxis(frame->pose().R.transpose() * last_keyframe->pose().R);
    stat_keyframe_rotation_ = fabs(angleaxis.angle());

    double rot_thresh = minimum_keyframe_rotation_;
    if (ba_kf_rot_omega_thresh_ > 0.0 && frame->angularVelocity().norm() >= ba_kf_rot_omega_thresh_) {
        rot_thresh = ba_kf_rot_high_omega_deg_ * D2R;
    }
    if ((stat_keyframe_interval_ > MAXIMUM_KEYFRAME_INTERVAL) ||
        (stat_keyframe_translation_ > minimum_keyframe_translation_) ||
        (stat_keyframe_rotation_ > rot_thresh)) {

        // 设置为关键帧, 附加帧清零
        frame->setKeyFrame();
        LOGI << "New lidar keyframe at " << Logging::doubleData(frame->stamp()) << " with interval "
             << stat_keyframe_interval_ << " s, translation " << stat_keyframe_translation_ << ", rotation "
             << stat_keyframe_rotation_;
    }

    return frame->isKeyFrame();
}

void LidarMap::addNewKeyFrame(LidarFrame::Ptr frame) {
    if (!keyframes_.empty()) {
        auto last_keyframe         = keyframes_.back();
        stat_keyframe_interval_    = frame->stamp() - last_keyframe->stamp();
        stat_keyframe_translation_ = (frame->pose().t - last_keyframe->pose().t).norm();
        Eigen::AngleAxisd angleaxis(frame->pose().R.transpose() * last_keyframe->pose().R);
        stat_keyframe_rotation_ = fabs(angleaxis.angle());
    }
    keyframes_.push_back(frame);

    // 构建新的ikdtree, 加入雷达系的点云
    new_ikd_tree_mutex_.lock();
    if (!new_ikd_tree_) {
        new_ikd_tree_ = std::make_shared<ikd_Tree::KD_TREE<PointType>>();
    }
    new_ikd_tree_->setDownsampleParam(downsample_size_);
    new_ikd_tree_->build(frame->pointCloudMap()->points);
    lidar_frame_map_[frame->id()] = std::move(new_ikd_tree_);
    new_ikd_tree_mutex_.unlock();

    // Allocate next tree synchronously (async TBB tasks may never run under
    // TBB_NUM_THREADS=1 / taskset single-core eval).
    new_ikd_tree_mutex_.lock();
    if (!new_ikd_tree_) {
        new_ikd_tree_ = std::make_shared<ikd_Tree::KD_TREE<PointType>>();
    }
    new_ikd_tree_mutex_.unlock();
}

void LidarMap::removeOldestLidarFrame() {
    marginalized_frame_ = keyframes_.front();
    keyframes_.pop_front();

    if (lidar_frame_map_.find(marginalized_frame_->id()) != lidar_frame_map_.end()) {
        auto ikd_tree = lidar_frame_map_[marginalized_frame_->id()];
        lidar_frame_map_.erase(marginalized_frame_->id());
        // Sync release: pending TBB tasks stall under single-thread eval.
        ikd_tree->release();
    }

    if (is_save_pointcloud_) {
        // 保存关键帧点云
        static uint64_t counts = 0;
        string frame_file      = frame_pcd_path_ + absl::StrFormat("/%d.pcd", counts++);

        pcl::PCDWriter pcd_writer;
        pcd_writer.writeBinaryCompressed(frame_file, *marginalized_frame_->pointCloudMapFull());

        Pose pose     = marginalized_frame_->pose();
        Quaterniond q = Quaterniond(pose.R);
        vector<double> data;
        data.push_back(marginalized_frame_->stamp());
        data.push_back(pose.t.x());
        data.push_back(pose.t.y());
        data.push_back(pose.t.z());
        data.push_back(q.x());
        data.push_back(q.y());
        data.push_back(q.z());
        data.push_back(q.w());
        lidar_pose_saver_->dump(data);

        data.clear();
        data.push_back(pose.t.x());
        data.push_back(pose.t.y());
        data.push_back(pose.t.z());
        data.push_back(q.w());
        data.push_back(q.x());
        data.push_back(q.y());
        data.push_back(q.z());
        pose_saver_->dump(data);
    }

    LOGI << "Remove lidar keyframe at " << Logging::doubleData(marginalized_frame_->stamp());
}

void LidarMap::removeNewestLidarFrame() {
    auto newest_frame = keyframes_.back();
    keyframes_.pop_back();

    if (lidar_frame_map_.find(newest_frame->id()) != lidar_frame_map_.end()) {
        auto ikd_tree = lidar_frame_map_[newest_frame->id()];
        lidar_frame_map_.erase(newest_frame->id());
        ikd_tree->release();
    }

    LOGI << "Remove lidar frame at " << Logging::doubleData(newest_frame->stamp());
}

void LidarMap::mergeNonKeyframes(const vector<LidarFrame::Ptr> &nonkeyframes, LidarFrame::Ptr keyframe) {
    Pose keyframe_pose = keyframe->pose();
    Pose nonkeyframe_pose, relative_pose;

    for (auto nonkeyframe : nonkeyframes) {
        nonkeyframe_pose = nonkeyframe->pose();

        // From nonkeyframe to keyframe
        relative_pose.R = keyframe_pose.R.transpose() * nonkeyframe_pose.R;
        relative_pose.t = keyframe_pose.R.transpose() * (nonkeyframe_pose.t - keyframe_pose.t);

        PointCloudCommon::pointCloudProjection(relative_pose, nonkeyframe->pointCloudMapFull(),
                                               nonkeyframe->pointCloudMapFull());

        // 点云累积
        *keyframe->pointCloudMapFull() += *nonkeyframe->pointCloudMapFull();
    }

    // 降采样
    downsample_filter_.setInputCloud(keyframe->pointCloudMapFull());
    downsample_filter_.filter(*keyframe->pointCloudMap());
}

bool LidarMap::lidarFrameProcessing(const std::deque<std::pair<IMU, IntegrationState>> &ins_window,
                                    const Pose &pose_b_l, LidarFrame::Ptr frame) {

    // 用于建立雷达帧的地图
    size_t points_size                = frame->rawPointCloud()->size();
    PointCloudPtr map_pointcloud_full = PointCloudPtr(new PointCloud);
    PointCloudPtr map_pointcloud      = PointCloudPtr(new PointCloud);
    map_pointcloud_full->resize(points_size);

    Pose lidar_pose;
    MISC::getPoseFromInsWindow(ins_window, pose_b_l, frame->stamp(), lidar_pose);
    double td = frame->timeDelay();

    auto undistortion_function = [&](const tbb::blocked_range<size_t> &range) {
        for (size_t k = range.begin(); k != range.end(); k++) {
            auto &raw = frame->rawPointCloud()->points[k];

            // 数据转换
            PointType point;
            point.intensity        = raw.intensity;
            point.getVector3fMap() = raw.getVector3fMap();

            // 当前点的位姿, 考虑每个点的时间偏移
            Pose curr_pose;
            MISC::getPoseFromInsWindow(ins_window, pose_b_l, raw.time + td, curr_pose);

            // 投影到第一个点的位姿上
            map_pointcloud_full->points[k] = PointCloudCommon::relativeProjection(lidar_pose, curr_pose, point);
        }
    };
    tbb::parallel_for(tbb::blocked_range<size_t>(0, points_size), undistortion_function);

    // 运动畸变补偿降采样的点云
    PointCloudPtr undis_pointcloud = PointCloudPtr(new PointCloud);
    undis_pointcloud->reserve(points_size);

    // 抽取降采样
    int num_points = 0;
    for (size_t k = 0; k < points_size; k++) {
        const auto &point = map_pointcloud_full->points[k];
        if (num_points++ % point_filter_num_ == 0) {
            undis_pointcloud->points.push_back(point);
        }
    }

    // 降采样
    PointCloudPtr down_pointcloud = PointCloudPtr(new PointCloud);
    downsample_filter_.setInputCloud(undis_pointcloud);
    downsample_filter_.filter(*down_pointcloud);

    // 投影到世界系
    frame->setPose(lidar_pose);
    PointCloudPtr world_pointcloud = PointCloudPtr(new PointCloud);
    PointCloudCommon::pointCloudProjection(lidar_pose, down_pointcloud, world_pointcloud);

    // 去畸变且降采样的点云
    frame->setUndistortedPointCloud(undis_pointcloud, down_pointcloud, world_pointcloud, map_pointcloud_full,
                                    map_pointcloud);

    return true;
}

bool LidarMap::lidarFrameProcessing(const IntegrationState &state, const Pose &pose_b_l, LidarFrame::Ptr frame) {
    // 直接累积静态点云, 无需去畸变

    // 用于建立雷达帧的地图
    size_t points_size                = frame->rawPointCloud()->size();
    PointCloudPtr map_pointcloud_full = PointCloudPtr(new PointCloud);
    PointCloudPtr map_pointcloud      = PointCloudPtr(new PointCloud);
    map_pointcloud_full->resize(points_size);

    Pose lidar_pose = MISC::stateToPoseWithExtrinsic(state, pose_b_l);
    for (size_t k = 0; k < points_size; k++) {
        auto &raw = frame->rawPointCloud()->points[k];

        // 数据转换
        PointType point;
        point.intensity        = raw.intensity;
        point.getVector3fMap() = raw.getVector3fMap();

        map_pointcloud_full->points[k] = point;
    }

    // 运动畸变补偿降采样的点云
    PointCloudPtr undis_pointcloud = PointCloudPtr(new PointCloud);
    undis_pointcloud->reserve(points_size);

    // 抽取降采样
    int num_points = 0;
    for (size_t k = 0; k < points_size; k++) {
        const auto &point = map_pointcloud_full->points[k];
        if (num_points++ % point_filter_num_ == 0) {
            undis_pointcloud->points.push_back(point);
        }
    }

    // 降采样
    PointCloudPtr down_pointcloud = PointCloudPtr(new PointCloud);
    downsample_filter_.setInputCloud(undis_pointcloud);
    downsample_filter_.filter(*down_pointcloud);

    // 投影到世界系
    frame->setPose(lidar_pose);
    PointCloudPtr world_pointcloud = PointCloudPtr(new PointCloud);
    PointCloudCommon::pointCloudProjection(lidar_pose, down_pointcloud, world_pointcloud);

    // 去畸变且降采样的点云
    frame->setUndistortedPointCloud(undis_pointcloud, down_pointcloud, world_pointcloud, map_pointcloud_full,
                                    map_pointcloud);

    return true;
}

int LidarMap::findFeaturesInMap(ikd_Tree::KD_TREE<PointType>::Ptr ikdtree, LidarFrame::Ptr ref_frame,
                                LidarFrame::Ptr cur_frame, F2fRefStats *stats) {

    auto pointcloud_lidar = cur_frame->pointCloudLidar();
    auto pointcloud_world = cur_frame->pointCloudWorld();
    size_t points_size    = pointcloud_lidar->size();

    // 特征保存在参考帧
    auto &features = ref_frame->features();

    // 分配内存
    features.resize(points_size);
    for (size_t k = 0; k < points_size; k++) {
        features[k] = std::make_shared<LidarFeature>();
    }

    // 世界系到参考雷达系的位姿变换
    Pose pose_ref_world;
    pose_ref_world.R = ref_frame->pose().R.transpose();
    pose_ref_world.t = -pose_ref_world.R * ref_frame->pose().t;

    vector<int> feature_types(points_size, 0);
    vector<int> feature_covered(points_size, 0);
    vector<int> feature_in_radius(points_size, 0);
    vector<double> feature_nn(points_size, 0.0);
    auto finding_function = [&](const tbb::blocked_range<size_t> &range) {
        for (size_t k = range.begin(); k != range.end(); k++) {
            const PointType &world = pointcloud_world->points[k];
            const PointType &lidar = pointcloud_lidar->points[k];

            // 投影到参考雷达帧坐标系
            PointType reference;
            reference.getVector3fMap() =
                (pose_ref_world.R * world.getVector3fMap().cast<double>() + pose_ref_world.t).cast<float>();

            vector<float> point_square_distance;
            vector<double> point_to_plane_dis;
            PointVector nearest_points;
            Vector3d unit_normal_vector;
            double norm_inverse = 0;
            double point_std    = point_to_plane_std_;
            auto feature_type   = LidarFeature::FEATURE_NONE;

            // 最近邻点搜索
            ikdtree->nearestSearch(reference, PLANE_ESTIMATION_POINT_SZIE, nearest_points, point_square_distance,
                                   MAXIMUM_SEARCH_SQUARE_DISTANCE);

            if (nearest_points.size() == static_cast<size_t>(PLANE_ESTIMATION_POINT_SZIE)) {
                feature_covered[k] = 1;

                if (point_square_distance.back() < MAXIMUM_SEARCH_SQUARE_DISTANCE) {
                    feature_in_radius[k] = 1;
                    feature_nn[k]        = std::sqrt(static_cast<double>(point_square_distance.back()));
                    // 拟合平面
                    bool is_plane =
                        PointCloudCommon::planeEstimation(nearest_points, plane_estimation_threshold_,
                                                          unit_normal_vector, norm_inverse, point_to_plane_dis);
                    // 平面检查
                    if (is_plane) {
                        // s = dis / sqrt(norm)
                        double dis =
                            fabs(unit_normal_vector.dot(reference.getVector3fMap().cast<double>()) + norm_inverse);
                        double scalar = dis / sqrt(lidar.getVector3fMap().norm());
                        if ((scalar < 0.1) && (dis < 4.5 * point_to_plane_std_)) {
                            feature_type     = LidarFeature::FEATURE_PLANE;
                            feature_types[k] = 1;
                        }
                    }
                }
            }

            // 更新特征
            features[k]->updateFeature(nearest_points, unit_normal_vector, norm_inverse, feature_type, false);
            features[k]->setPointStd(point_std);
            // Plane thickness Γ of the five nearest neighbors (BA-LINS eq. 6)
            if (!point_to_plane_dis.empty()) {
                double gamma = 0.0;
                for (double d : point_to_plane_dis) {
                    gamma += d * d;
                }
                gamma /= static_cast<double>(point_to_plane_dis.size());
                features[k]->setPlaneThickness(gamma);
            }
        }
    };
    tbb::parallel_for(tbb::blocked_range<size_t>(0, points_size), finding_function);

    // 统计有效特征
    int num_features = std::accumulate(feature_types.begin(), feature_types.end(), 0);
    int num_covered  = std::accumulate(feature_covered.begin(), feature_covered.end(), 0);

    cur_frame->setNumFeatures(num_features);
    cur_frame->setNumCovered(num_covered);

    if (stats) {
        stats->planes    = num_features;
        stats->covered   = num_covered;
        stats->in_radius = std::accumulate(feature_in_radius.begin(), feature_in_radius.end(), 0);
        stats->sum_nn    = std::accumulate(feature_nn.begin(), feature_nn.end(), 0.0);
        stats->map_pts   = 0;
        if (ref_frame->pointCloudMap() && !ref_frame->pointCloudMap()->empty()) {
            stats->map_pts = ref_frame->pointCloudMap()->size();
        }
    }

    return num_features;
}

bool LidarMap::refineCurrentPoseAgainstRef(LidarFrame::Ptr ref_frame, LidarFrame::Ptr cur_frame) {
    if (!ref_frame || !cur_frame || !cur_frame->pointCloudLidar()) {
        return false;
    }
    const auto &features     = ref_frame->features();
    const auto &points_lidar = cur_frame->pointCloudLidar()->points;
    if (features.size() != points_lidar.size() || features.empty()) {
        return false;
    }

    Pose pose_c = cur_frame->pose();
    const Pose &pose_r = ref_frame->pose();
    Pose pose_rw;
    pose_rw.R = pose_r.R.transpose();
    pose_rw.t = -pose_rw.R * pose_r.t;

    const double huber = point_to_plane_std_;
    double last_cost   = std::numeric_limits<double>::infinity();
    int used           = 0;

    for (int iter = 0; iter < 6; ++iter) {
        Eigen::Matrix<double, 6, 6> H = Eigen::Matrix<double, 6, 6>::Zero();
        Eigen::Matrix<double, 6, 1> b = Eigen::Matrix<double, 6, 1>::Zero();
        double cost                  = 0.0;
        used                         = 0;

        for (size_t k = 0; k < features.size(); ++k) {
            const auto &feature = features[k];
            if (!feature || feature->featureType() != LidarFeature::FEATURE_PLANE || feature->isOutlier()) {
                continue;
            }
            const Vector3d p_l = points_lidar[k].getVector3fMap().cast<double>();
            const Vector3d p_w = pose_c.R * p_l + pose_c.t;
            const Vector3d p_r = pose_rw.R * p_w + pose_rw.t;
            const Vector3d &n  = feature->unitNormalVector();
            const double r     = n.dot(p_r) + feature->normInverse();

            // Weight: Huber on residual / σ
            const double abs_r = std::fabs(r);
            double w           = 1.0;
            if (abs_r > huber) {
                w = huber / abs_r;
            }

            // Left perturbation on cur pose: p_w' ≈ δθ×(R p_l) + R p_l + t + δt
            // ⇒ dp_w/dδθ = -[R p_l]_× , dp_w/dδt = I ; dp_r = R_rw dp_w
            const Vector3d Rp   = pose_c.R * p_l;
            Eigen::Matrix<double, 1, 6> J;
            const Vector3d n_w  = pose_rw.R.transpose() * n; // n^T R_rw = (R_rw^T n)^T
            J.block<1, 3>(0, 0) = -n_w.transpose() * Rotation::skewSymmetric(Rp);
            J.block<1, 3>(0, 3) = n_w.transpose();

            H += w * J.transpose() * J;
            b += w * J.transpose() * r;
            cost += w * r * r;
            ++used;
        }

        if (used < 30) {
            return false;
        }

        H.diagonal().array() += 1e-6;
        Eigen::Matrix<double, 6, 1> dx = H.ldlt().solve(-b);
        if (!dx.allFinite()) {
            return false;
        }

        const double dtheta = dx.head<3>().norm();
        const double dtrans = dx.tail<3>().norm();
        pose_c.R            = Rotation::rotvec2quaternion(dx.head<3>()).toRotationMatrix() * pose_c.R;
        pose_c.t += dx.tail<3>();

        if (cost > last_cost * 1.001 && iter > 0) {
            break;
        }
        last_cost = cost;
        if (dtheta < 1e-5 && dtrans < 1e-5) {
            break;
        }
    }

    // Apply refined pose + world cloud (association prior only; optimizer still owns states).
    const Pose pose_before = cur_frame->pose();
    Eigen::AngleAxisd dR(pose_before.R.transpose() * pose_c.R);
    const double d_yaw  = Rotation::matrix2euler(pose_before.R.transpose() * pose_c.R).z() * R2D;
    const double d_t    = (pose_c.t - pose_before.t).norm();
    cur_frame->setPose(pose_c);
    PointCloudCommon::pointCloudProjection(pose_c, cur_frame->pointCloudLidar(), cur_frame->pointCloudWorld());

    LOGI << "H3 pose-refine vs nearest KF used=" << used << " d_t=" << d_t << " m d_yaw=" << d_yaw
         << " deg |omega|=" << cur_frame->angularVelocity().norm() << " t=" << Logging::doubleData(cur_frame->stamp());
    (void)dR;
    return true;
}

bool LidarMap::addNewPointCloudToMap(PointCloudPtr map_pointcloud) {
    if (!marginalized_frame_) {
        return false;
    }

    // 可视化点云
    PointCloudCommon::pointCloudProjection(marginalized_frame_->pose(), marginalized_frame_->pointCloudMapFull(),
                                           map_pointcloud);
    if (is_save_pointcloud_ && !map_pointcloud->empty()) {
        // Sample before accumulation so the global map never holds every raw scan.
        std::mt19937 generator(marginalized_frame_->id());
        std::sample(map_pointcloud->begin(), map_pointcloud->end(), std::back_inserter(*saved_pointcloud_),
                    map_pointcloud->size() / 10, generator);
    }
    marginalized_frame_ = nullptr;

    return true;
}

bool LidarMap::updateLidarFeaturesInMap() {
    TimeCost timecost;

    // 搜索特征点
    vector<int> frame_features(keyframes_.size());
    size_t frame_size = keyframes_.size();
    auto cur_frame    = keyframes_.back();
    std::vector<F2fRefStats> ref_stats(frame_size > 0 ? frame_size - 1 : 0);

    // H3: refine INS prior on nearest KF F2F before projecting into older maps.
    // Keeps paper FF gates / min_kf=5; only improves the association pose seed.
    if (use_lidar_ba_ && ba_assoc_pose_refine_ && frame_size >= 2) {
        auto nearest   = keyframes_[frame_size - 2];
        auto ikdtree_n = lidar_frame_map_[nearest->id()];
        findFeaturesInMap(ikdtree_n, nearest, cur_frame, nullptr);
        refineCurrentPoseAgainstRef(nearest, cur_frame);
    }

    auto updating_function = [&](const tbb::blocked_range<size_t> &range) {
        for (size_t k = range.begin(); k != range.end(); k++) {
            auto ref_frame = keyframes_[k];

            auto ikdtree      = lidar_frame_map_[ref_frame->id()];
            frame_features[k] = findFeaturesInMap(ikdtree, ref_frame, cur_frame, &ref_stats[k]);
        }
    };
    tbb::parallel_for(tbb::blocked_range<size_t>(0, frame_size - 1), updating_function);

    // Build multi-keyframe same-plane associations for BA-LINS before viz overwrite.
    if (use_lidar_ba_) {
        buildSamePlaneAssociations();
    }

    // 拷贝与最近的关键帧的特征用于可视化
    cur_frame->features() = keyframes_[keyframes_.size() - 2]->features();
    frame_features.back() = cur_frame->numFeatures();

    stat_newest_features_  = frame_features.back();
    stat_average_features_ = std::accumulate(frame_features.begin(), frame_features.end(), 0.0) / keyframes_.size();

    stat_update_feature_timecost_ = timecost.costInMillisecond();
    // Per-ref F2F plane counts (index 0..n-2); helps separate F2F fail vs BA KF gate.
    std::string f2f_hist;
    for (size_t i = 0; i + 1 < frame_features.size(); ++i) {
        if (i) {
            f2f_hist += ",";
        }
        f2f_hist += std::to_string(frame_features[i]);
    }
    LOGI << "Find the newest " << stat_newest_features_ << " featureas and average " << stat_average_features_
         << " features at " << Logging::doubleData(keyframes_.back()->stamp())
         << " omega=" << keyframes_.back()->angularVelocity().norm() << ", "
         << "update map cost " << stat_update_feature_timecost_ << " ms"
         << ", BA associations " << cur_frame->samePlaneAssociations().size()
         << " f2f_planes=[" << f2f_hist << "]";

    // H3 geometry: relative pose + search funnel per ref (oldest→newest).
    if (!ref_stats.empty()) {
        std::string geom;
        for (size_t i = 0; i < ref_stats.size(); ++i) {
            const auto &ref = keyframes_[i];
            const Vector3d dt = cur_frame->pose().t - ref->pose().t;
            Eigen::AngleAxisd aa(ref->pose().R.transpose() * cur_frame->pose().R);
            const double rel_yaw =
                Rotation::matrix2euler(ref->pose().R.transpose() * cur_frame->pose().R).z() * R2D;
            const double med_nn =
                (ref_stats[i].in_radius > 0) ? (ref_stats[i].sum_nn / ref_stats[i].in_radius) : -1.0;
            if (i) {
                geom += " | ";
            }
            geom += "r" + std::to_string(i) + ":dt=" + Logging::doubleData(dt.norm()) +
                    " dyaw=" + Logging::doubleData(rel_yaw) + " map=" + std::to_string(ref_stats[i].map_pts) +
                    " cov=" + std::to_string(ref_stats[i].covered) +
                    " rad=" + std::to_string(ref_stats[i].in_radius) +
                    " pl=" + std::to_string(ref_stats[i].planes) +
                    " nn=" + Logging::doubleData(med_nn);
            (void)aa;
        }
        LOGI << "H3geom t=" << Logging::doubleData(cur_frame->stamp())
             << " omega=" << cur_frame->angularVelocity().norm() << " " << geom;
    }

    return true;
}

void LidarMap::buildSamePlaneAssociations() {
    auto cur_frame = keyframes_.back();
    auto &associations = cur_frame->samePlaneAssociations();
    associations.clear();

    if (keyframes_.size() < static_cast<size_t>(kMinSamePlanePoints)) {
        return;
    }

    const auto &points_lidar = cur_frame->pointCloudLidar()->points;
    const size_t points_size = points_lidar.size();
    const size_t cur_index   = keyframes_.size() - 1;

    associations.resize(points_size);

    // H3: count why BA associations die (esp. high-|ω| turn).
    std::atomic<int> n_fail_few_kf{0};
    std::atomic<int> n_fail_inlier{0};
    std::atomic<int> n_ok{0};
    std::atomic<long long> sum_pre_kf{0};
    std::atomic<long long> sum_f2f_plane_hits{0};

    auto build_function = [&](const tbb::blocked_range<size_t> &range) {
        for (size_t k = range.begin(); k != range.end(); ++k) {
            auto assoc = std::make_shared<SamePlaneAssociation>();
            assoc->source_point_index = k;

            // Observations from older keyframes (successful F2F plane matches)
            std::vector<double> thicknesses;
            int f2f_plane_hits = 0;
            for (size_t i = 0; i + 1 < keyframes_.size(); ++i) {
                auto ref_frame = keyframes_[i];
                if (k >= ref_frame->features().size()) {
                    continue;
                }
                const auto &feature = ref_frame->features()[k];
                if (!feature || feature->featureType() != LidarFeature::FEATURE_PLANE || feature->isOutlier()) {
                    continue;
                }
                if (feature->nearestPoints().empty()) {
                    continue;
                }
                ++f2f_plane_hits;

                // Paper §V.E / Table VI: 2nd-NN best; ba_neighbor_index<0 ⇒ all five NNs.
                const auto &nn = feature->nearestPoints();
                std::vector<int> nn_indices;
                if (ba_neighbor_index_ < 0) {
                    for (int ni = 0; ni < static_cast<int>(nn.size()); ++ni) {
                        nn_indices.push_back(ni);
                    }
                } else {
                    int nn_idx = ba_neighbor_index_;
                    if (nn_idx >= static_cast<int>(nn.size())) {
                        nn_idx = static_cast<int>(nn.size()) - 1;
                    }
                    nn_indices.push_back(std::max(nn_idx, 0));
                }

                for (int nn_idx : nn_indices) {
                    SamePlanePoint obs;
                    obs.keyframe_index  = i;
                    obs.point_lidar     = nn[static_cast<size_t>(nn_idx)].getVector3fMap().cast<double>();
                    obs.velocity        = ref_frame->velocity();
                    obs.omega           = ref_frame->angularVelocity();
                    obs.time_delay      = ref_frame->timeDelay();
                    obs.plane_thickness = feature->planeThickness();
                    assoc->points.push_back(obs);
                }
                thicknesses.push_back(feature->planeThickness());
            }
            sum_f2f_plane_hits.fetch_add(f2f_plane_hits, std::memory_order_relaxed);

            // Latest keyframe source point
            SamePlanePoint cur_obs;
            cur_obs.keyframe_index  = cur_index;
            cur_obs.point_lidar     = points_lidar[k].getVector3fMap().cast<double>();
            cur_obs.velocity        = cur_frame->velocity();
            cur_obs.omega           = cur_frame->angularVelocity();
            cur_obs.time_delay      = cur_frame->timeDelay();
            cur_obs.plane_thickness = 0.0;
            assoc->points.push_back(cur_obs);

            // Paper §IV.C: ≥5 same-plane points after cull (𝒦_j = successful-F2F
            // subset only — not the full window). With 2nd-NN (1 obs/KF) that is
            // unique KFs ≥ kMinSamePlanePoints (5).
            std::unordered_set<size_t> unique_kfs;
            for (const auto &obs : assoc->points) {
                unique_kfs.insert(obs.keyframe_index);
            }
            sum_pre_kf.fetch_add(static_cast<long long>(unique_kfs.size()), std::memory_order_relaxed);
            if (static_cast<int>(unique_kfs.size()) < kMinSamePlanePoints) {
                assoc->valid = false;
                associations[k] = assoc;
                n_fail_few_kf.fetch_add(1, std::memory_order_relaxed);
                continue;
            }

            // Eq. 14 averages squared local thicknesses over reference frames only.
            const double sigma_floor = std::max(ba_min_adaptive_std_, 1e-6);
            double sigma             = sigma_floor;
            if (!thicknesses.empty()) {
                double sum_sq = 0.0;
                for (double g : thicknesses) {
                    sum_sq += g * g;
                }
                // N-1 in the paper when N = |𝒦|; here thicknesses already exclude latest.
                const double denom = std::max(static_cast<double>(thicknesses.size()), 1.0);
                double cov         = sum_sq / denom;
                sigma              = std::sqrt(std::max(cov, sigma_floor * sigma_floor));
            }
            assoc->adaptive_std = sigma;

            // Outlier culling (§IV.C): Σ_Γ = 2 σ_ε⁴  =>  σ_ε = (Σ_Γ/2)^{1/4}.
            // Floor cull gate with pairwise 0.1 m (FF-LINS plane check scale) — does NOT
            // feed into factor √info (assoc->adaptive_std stays adaptive).
            double sigma_gamma_sq = sigma * sigma;
            double sigma_eps      = std::pow(std::max(sigma_gamma_sq / 2.0, 1e-16), 0.25);
            sigma_eps             = std::max(sigma_eps, point_to_plane_std_);

            std::vector<Vector3d> points_w;
            points_w.reserve(assoc->points.size());
            for (const auto &obs : assoc->points) {
                const auto &kf = keyframes_[obs.keyframe_index];
                points_w.emplace_back(kf->pose().R * obs.point_lidar + kf->pose().t);
            }

            // PCA plane fit (stable when the plane passes near the world origin)
            Vector3d centroid = Vector3d::Zero();
            for (const auto &pw : points_w) {
                centroid += pw;
            }
            centroid /= static_cast<double>(points_w.size());
            Eigen::Matrix3d cov_p = Eigen::Matrix3d::Zero();
            for (const auto &pw : points_w) {
                Vector3d d = pw - centroid;
                cov_p += d * d.transpose();
            }
            Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig(cov_p);
            Vector3d n_w = eig.eigenvectors().col(0);
            double d_w   = -n_w.dot(centroid);
            if (n_w.dot(centroid) + d_w < 0.0) {
                n_w = -n_w;
                d_w = -d_w;
            }

            std::vector<SamePlanePoint> inliers;
            inliers.reserve(assoc->points.size());
            for (size_t i = 0; i < assoc->points.size(); ++i) {
                double eps = n_w.dot(points_w[i]) + d_w;
                if (std::fabs(eps) <= 3.0 * sigma_eps) {
                    inliers.push_back(assoc->points[i]);
                }
            }

            assoc->points = std::move(inliers);
            std::unordered_set<size_t> inlier_kfs;
            for (const auto &obs : assoc->points) {
                inlier_kfs.insert(obs.keyframe_index);
            }
            assoc->valid = static_cast<int>(inlier_kfs.size()) >= kMinSamePlanePoints;
            if (!assoc->valid) {
                n_fail_inlier.fetch_add(1, std::memory_order_relaxed);
            } else {
                n_ok.fetch_add(1, std::memory_order_relaxed);
            }
            if (assoc->valid) {
                // Diagnostic plane only. The BA factor refits it at every evaluation.
                std::vector<Vector3d> inlier_w;
                inlier_w.reserve(assoc->points.size());
                for (const auto &obs : assoc->points) {
                    const auto &kf = keyframes_[obs.keyframe_index];
                    inlier_w.emplace_back(kf->pose().R * obs.point_lidar + kf->pose().t);
                }
                Vector3d c = Vector3d::Zero();
                for (const auto &pw : inlier_w) {
                    c += pw;
                }
                c /= static_cast<double>(inlier_w.size());
                Eigen::Matrix3d cov_i = Eigen::Matrix3d::Zero();
                for (const auto &pw : inlier_w) {
                    Vector3d d = pw - c;
                    cov_i += d * d.transpose();
                }
                Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eig_i(cov_i);
                n_w = eig_i.eigenvectors().col(0);
                d_w = -n_w.dot(c);
                if (std::abs(n_w.z()) > 0.8) {
                    if (n_w.z() < 0.0) {
                        n_w = -n_w;
                        d_w = -d_w;
                    }
                } else if (n_w.dot(c) + d_w < 0.0) {
                    n_w = -n_w;
                    d_w = -d_w;
                }
                // Store association-time plane for diagnostics only; the scalar
                // Γ factor re-fits (n,d) each Evaluate (relative constraint).
                assoc->unit_normal  = n_w;
                assoc->norm_inverse = d_w;
                // Optional downweighting of horizontal planes during fast turns.
                if (ba_floor_std_scale_ > 1.0 && std::fabs(n_w.z()) >= ba_floor_nz_thresh_ &&
                    cur_frame->angularVelocity().norm() >= ba_floor_omega_thresh_) {
                    assoc->adaptive_std *= ba_floor_std_scale_;
                }
            }
            associations[k] = assoc;
        }
    };
    tbb::parallel_for(tbb::blocked_range<size_t>(0, points_size), build_function);

    // Compact valid associations only
    std::vector<SamePlaneAssociation::Ptr> valid;
    valid.reserve(associations.size());
    for (auto &a : associations) {
        if (a && a->valid) {
            valid.push_back(a);
        }
    }
    associations.swap(valid);

    // H3 funnel: F2F plane hits → KF gate → 3σ inlier gate → valid BA assoc.
    const double inv_pts = (points_size > 0) ? (1.0 / static_cast<double>(points_size)) : 0.0;
    const int n_older    = std::max(static_cast<int>(keyframes_.size()) - 1, 1);
    LOGI << "H3 BA funnel t=" << Logging::doubleData(cur_frame->stamp())
         << " omega=" << cur_frame->angularVelocity().norm() << " pts=" << points_size
         << " mean_f2f_plane_kfs=" << (sum_f2f_plane_hits.load() * inv_pts)
         << "/" << n_older << " mean_pre_unique_kf=" << (sum_pre_kf.load() * inv_pts)
         << " fail_few_kf=" << n_fail_few_kf.load() << " fail_inlier=" << n_fail_inlier.load()
         << " ok=" << n_ok.load() << " min_kf=" << kMinSamePlanePoints;

    // H3 / Fig.13: BA measurement count should be ~1 order below pairwise F2F.
    int pairwise_equiv = 0;
    for (size_t i = 0; i + 1 < keyframes_.size(); ++i) {
        for (const auto &feature : keyframes_[i]->features()) {
            if (feature && feature->featureType() == LidarFeature::FEATURE_PLANE && !feature->isOutlier()) {
                ++pairwise_equiv;
            }
        }
    }
    double mean_sg               = 0.0;
    double mean_abs_nz           = 0.0;
    double mean_gamma_over_sigma = 0.0;
    int n_horiz                  = 0;
    for (const auto &a : associations) {
        mean_sg += a->adaptive_std;
        mean_abs_nz += std::abs(a->unit_normal.z());
        if (std::abs(a->unit_normal.z()) > 0.7) {
            ++n_horiz;
        }
        double gamma_a = 0.0;
        for (const auto &obs : a->points) {
            const auto &kf = keyframes_[obs.keyframe_index];
            Vector3d pw    = kf->pose().R * obs.point_lidar + kf->pose().t;
            const double e = a->unit_normal.dot(pw) + a->norm_inverse;
            gamma_a += e * e;
        }
        if (!a->points.empty()) {
            gamma_a /= static_cast<double>(a->points.size());
        }
        mean_gamma_over_sigma += gamma_a / std::max(a->adaptive_std, 1e-12);
    }
    if (!associations.empty()) {
        const double inv = 1.0 / static_cast<double>(associations.size());
        mean_sg *= inv;
        mean_abs_nz *= inv;
        mean_gamma_over_sigma *= inv;
    }
    LOGI << "BA meas count: associations=" << associations.size()
         << " pairwise_equiv=" << pairwise_equiv
         << " ratio=" << (pairwise_equiv > 0 ? static_cast<double>(associations.size()) / pairwise_equiv : 0.0)
         << " mean_sigma_Gamma=" << mean_sg
         << " mean_|r|=Gamma/sigma=" << mean_gamma_over_sigma
         << " mean_|nz|=" << mean_abs_nz
         << " horiz_frac=" << (associations.empty() ? 0.0 : static_cast<double>(n_horiz) / associations.size())
         << " residual_mode=" << ba_residual_mode_
         << " ba_marginalize=" << (ba_marginalize_ ? 1 : 0);
}

bool LidarMap::saveMapPointCloud() {
    if (!is_save_pointcloud_ || saved_pointcloud_->empty()) {
        return false;
    }
    LOGI << "Saving " << saved_pointcloud_->size() << " map points to " << pcd_file_;
    pcl::PCDWriter writer;
    return writer.writeBinaryCompressed(pcd_file_, *saved_pointcloud_) == 0;
}

const vector<double> &LidarMap::statisticParameters() {
    statistic_parameters_.clear();

    statistic_parameters_.push_back(keyframes_.back()->stamp());
    statistic_parameters_.push_back(stat_average_features_);
    statistic_parameters_.push_back(stat_newest_features_);
    statistic_parameters_.push_back(keyframes_.back()->pointCloudLidarFull()->size());
    statistic_parameters_.push_back(stat_keyframe_interval_);
    statistic_parameters_.push_back(stat_keyframe_translation_);
    statistic_parameters_.push_back(stat_keyframe_rotation_ * R2D);
    statistic_parameters_.push_back(stat_update_feature_timecost_);

    return statistic_parameters_;
}

} // namespace lidar
