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

#ifndef LIDAR_MAP_H
#define LIDAR_MAP_H

#include "common/integration_state.h"
#include "common/types.h"

#include "fileio/filesaver.h"

#include "lidar/ikd-Tree/ikd_Tree.h"
#include "lidar/lidar_frame.h"
#include "lidar/pointcloud.h"

#include <pcl/filters/voxel_grid.h>
#include <tbb/tbb.h>

#include <memory>

namespace lidar {

using std::string;
using std::vector;
class LidarMap {

public:
    typedef std::shared_ptr<LidarMap> Ptr;
    typedef std::unique_lock<std::mutex> Lock;

    LidarMap() = delete;
    LidarMap(const string &configfile, const string &outputpath);

    bool lidarFrameProcessing(const std::deque<std::pair<IMU, IntegrationState>> &ins_window, const Pose &pose_b_l,
                              LidarFrame::Ptr frame);
    bool lidarFrameProcessing(const IntegrationState &state, const Pose &pose_b_l, LidarFrame::Ptr frame);

    bool addNewPointCloudToMap(PointCloudPtr map_pointcloud);
    bool updateLidarFeaturesInMap();

    const vector<double> &statisticParameters();
    bool saveMapPointCloud();

    bool keyframeSelection(LidarFrame::Ptr frame);
    void mergeNonKeyframes(const vector<LidarFrame::Ptr> &nonkeyframes, LidarFrame::Ptr keyframe);
    void addNewKeyFrame(LidarFrame::Ptr frame);
    void removeOldestLidarFrame();
    void removeNewestLidarFrame();

    const std::deque<LidarFrame::Ptr> &keyframes() {
        return keyframes_;
    }

    bool isWindowFull() {
        return keyframes_.size() > window_size_;
    }

    bool isWindowHalfFull() {
        return keyframes_.size() > window_size_ / 2;
    }

    bool useLidarBa() const {
        return use_lidar_ba_;
    }

    bool usePairwiseLidarFactor() const {
        return use_pairwise_lidar_factor_;
    }

    int baResidualMode() const {
        return ba_residual_mode_;
    }

    bool baMarginalize() const {
        return ba_marginalize_;
    }

    bool baComplementPairwise() const {
        return ba_complement_pairwise_;
    }

    // Minimum keyframes (incl. latest) for a valid BA association.
    // Paper §IV.C: "at least five points" after cull. Keep 5 for tip (min=4 undid yaw).
    static constexpr int kMinSamePlanePoints = 5;

private:
    struct F2fRefStats {
        int planes{0};
        int covered{0};     // 5-NN returned
        int in_radius{0};   // farthest of 5 within search radius
        double sum_nn{0.0}; // sum of sqrt(nn^2) over in_radius hits
        size_t map_pts{0};
    };

    int findFeaturesInMap(ikd_Tree::KD_TREE<PointType>::Ptr ikdtree, LidarFrame::Ptr ref_frame,
                          LidarFrame::Ptr cur_frame, F2fRefStats *stats = nullptr);
    // Paper F2F uses INS prior pose; during high-|ω| that prior can push old-map
    // projections outside the 2.2 m search. Refine cur pose on the nearest KF's
    // F2F planes (fixed ref), then re-project before multi-KF association.
    bool refineCurrentPoseAgainstRef(LidarFrame::Ptr ref_frame, LidarFrame::Ptr cur_frame);
    void buildSamePlaneAssociations();

private:
    // 平面拟合的点数
    const int PLANE_ESTIMATION_POINT_SZIE = PointCloudCommon::PLANE_ESTIMATION_POINT_SZIE;
    // 最近邻点搜索的最大平方距离
    const double MAXIMUM_SEARCH_SQUARE_DISTANCE = 5.0; // 5 m^2

    // 关键帧选择最小旋转角度 (default 10° matches FF-LINS; overridable via yaml)
    double minimum_keyframe_rotation_{10 * D2R};
    // Optional: denser KF rotation only while |ω| is high (BA multi-KF FOV at turns).
    double ba_kf_rot_omega_thresh_{0.0};     // rad/s; 0 = disabled
    double ba_kf_rot_high_omega_deg_{5.0};   // deg when |ω| ≥ thresh
    // 关键帧选择最长时间间隔
    const double MAXIMUM_KEYFRAME_INTERVAL = 0.5 * 0.95; // 0.5 s

    // 地图
    std::unordered_map<ulong, ikd_Tree::KD_TREE<PointType>::Ptr> lidar_frame_map_;
    pcl::VoxelGrid<PointType> downsample_filter_;
    LidarFrame::Ptr marginalized_frame_;

    // 雷达数据
    std::deque<LidarFrame::Ptr> keyframes_;
    tbb::task_group task_group_;
    ikd_Tree::KD_TREE<PointType>::Ptr new_ikd_tree_{nullptr};
    std::mutex new_ikd_tree_mutex_;

    // 点云处理参数
    double plane_estimation_threshold_;
    double downsample_size_;
    double point_to_plane_std_;
    double lidar_frame_rate_;
    double lidar_frame_dt_;
    double minimum_keyframe_translation_;
    int point_filter_num_;
    bool use_lidar_ba_{false};
    bool use_pairwise_lidar_factor_{true};
    // Seed cur pose from nearest-KF F2F before multi-KF BA association.
    bool ba_assoc_pose_refine_{true};
    // Floor for σ_Γ (m²). Soft only — do not clamp BA info to pairwise 0.1 m.
    double ba_min_adaptive_std_{1e-6};
    // Paper ablation (Table VI): 2nd nearest neighbor works best (0-based index 1).
    // Set to -1 to use all five neighbors per keyframe (stronger plane, heavier factor).
    int ba_neighbor_index_{1};
    // 0 = Γ, 1 = √Γ, 2 = stacked ε (M3). Default Γ.
    int ba_residual_mode_{0};
    // If false, BA factors are window-only (not marginalized) — H4 probe.
    bool ba_marginalize_{true};
    // Ablation only (not paper): keep pairwise for points without a BA association.
    // Paper mainline replaces pairwise once BA exists (this flag false).
    bool ba_complement_pairwise_{false};
    // Inflate σ_Γ for near-horizontal planes (|n_z|≥thresh) when |ω| is high so
    // floors do not dominate the sharp-turn window after χ². 1.0 = off (default).
    double ba_floor_std_scale_{1.0};
    double ba_floor_nz_thresh_{0.85};
    double ba_floor_omega_thresh_{0.7}; // rad/s; only apply scale when |ω|≥this

    size_t window_size_;

    bool is_save_pointcloud_;
    string pcd_file_, frame_pcd_path_;
    PointCloudPtr saved_pointcloud_;
    FileSaver::Ptr lidar_pose_saver_, pose_saver_;

    // 统计参数
    vector<double> statistic_parameters_;
    int stat_average_features_;
    int stat_newest_features_;

    double stat_keyframe_interval_;
    double stat_keyframe_translation_;
    double stat_keyframe_rotation_;
    double stat_update_feature_timecost_;
};

} // namespace lidar

#endif // LIDAR_MAP_H
