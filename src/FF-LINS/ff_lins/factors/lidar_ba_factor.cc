#include "factors/lidar_ba_factor.h"

#include "common/rotation.h"

#include <Eigen/Dense>
#include <cmath>

namespace {

bool fitPlanePca(const std::vector<Vector3d> &points, Vector3d &n_w, double &d_w) {
    const size_t n = points.size();
    if (n < 3) {
        return false;
    }
    Vector3d centroid = Vector3d::Zero();
    for (const auto &p : points) {
        centroid += p;
    }
    centroid /= static_cast<double>(n);

    Eigen::Matrix3d cov = Eigen::Matrix3d::Zero();
    for (const auto &p : points) {
        Vector3d d = p - centroid;
        cov += d * d.transpose();
    }
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> solver(cov);
    if (solver.info() != Eigen::Success) {
        return false;
    }
    n_w = solver.eigenvectors().col(0);
    d_w = -n_w.dot(centroid);
    if (n_w.dot(centroid) + d_w < 0.0) {
        n_w = -n_w;
        d_w = -d_w;
    }
    return true;
}

} // namespace

void LidarBaFactor::initParameterBlocks() {
    if (mode_ == BaResidualMode::StackedEps) {
        set_num_residuals(static_cast<int>(num_points_));
    } else {
        set_num_residuals(1);
    }
    mutable_parameter_block_sizes()->clear();
    for (size_t i = 0; i < num_poses_; ++i) {
        mutable_parameter_block_sizes()->push_back(7);
    }
    mutable_parameter_block_sizes()->push_back(7);
    mutable_parameter_block_sizes()->push_back(1);
}

void LidarBaFactor::setWeight(double sigma_gamma) {
    if (mode_ == BaResidualMode::StackedEps) {
        // σ_ε from eq.7: Σ_Γ = 2 σ_ε⁴  =>  σ_ε = (Σ_Γ/2)^{1/4}
        // Keep adaptive σ_ε (floor 1e-3). √N-softening + 0.05 floor diverged on 120s.
        const double sg  = std::max(sigma_gamma, 1e-6);
        double sigma_eps = std::pow(sg * sg / 2.0, 0.25);
        sigma_eps        = std::max(sigma_eps, 1e-3);
        sqrt_info_       = 1.0 / sigma_eps;
        if (sqrt_info_ > 1e3) {
            sqrt_info_ = 1e3;
        }
    } else if (mode_ == BaResidualMode::SqrtGamma) {
        const double sg = std::max(sigma_gamma, 1e-6);
        sqrt_info_      = 1.0 / std::sqrt(sg);
        if (sqrt_info_ > 1e3) {
            sqrt_info_ = 1e3;
        }
    } else {
        const double sg = std::max(sigma_gamma, 1e-6);
        sqrt_info_      = 1.0 / sg;
        if (sqrt_info_ > 1e4) {
            sqrt_info_ = 1e4;
        }
    }
}

LidarBaFactor::LidarBaFactor(const std::vector<Vector3d> &points_lidar, const std::vector<int> &pose_index,
                             const std::vector<Vector3d> &vel, const std::vector<Vector3d> &omega,
                             const std::vector<double> &td_ref, size_t num_poses, double sigma_gamma,
                             BaResidualMode mode)
    : points_lidar_(points_lidar)
    , pose_index_(pose_index)
    , vel_(vel)
    , omega_(omega)
    , td_ref_(td_ref)
    , mode_(mode)
    , num_poses_(num_poses)
    , num_points_(points_lidar.size()) {
    setWeight(sigma_gamma);
    initParameterBlocks();
}

bool LidarBaFactor::Evaluate(double const *const *parameters, double *residuals, double **jacobians) const {
    const double *extrinsic = parameters[num_poses_];
    const double td         = parameters[num_poses_ + 1][0];

    Vector3d t_b_l(extrinsic[0], extrinsic[1], extrinsic[2]);
    Quaterniond q_b_l(extrinsic[6], extrinsic[3], extrinsic[4], extrinsic[5]);
    Matrix3d R_b_l = q_b_l.toRotationMatrix();

    std::vector<Matrix3d> R_w_b_list(num_poses_);
    std::vector<Matrix3d> R_b_bb_list(num_poses_);
    std::vector<Matrix3d> R_w_bb(num_poses_);
    std::vector<Vector3d> t_w_bb(num_poses_);
    std::vector<Vector3d> points_w(num_points_);
    std::vector<Vector3d> p_b(num_points_);

    for (size_t i = 0; i < num_points_; ++i) {
        const size_t pi    = static_cast<size_t>(pose_index_[i]);
        const double *pose = parameters[pi];
        Vector3d t_w_b(pose[0], pose[1], pose[2]);
        Quaterniond q_w_b(pose[6], pose[3], pose[4], pose[5]);
        Matrix3d R_w_b = q_w_b.toRotationMatrix();
        R_w_b_list[pi] = R_w_b;

        const double dt = td - td_ref_[i];
        Matrix3d R_b_bb = Matrix3d::Identity() + Rotation::skewSymmetric(omega_[i] * dt);
        R_b_bb_list[pi] = R_b_bb;
        R_w_bb[pi]      = R_w_b * R_b_bb;
        t_w_bb[pi]      = t_w_b + vel_[i] * dt;

        p_b[i]      = R_b_l * points_lidar_[i] + t_b_l;
        points_w[i] = R_w_bb[pi] * p_b[i] + t_w_bb[pi];
    }

    auto zero_jacs = [&]() {
        if (!jacobians) {
            return;
        }
        for (size_t b = 0; b < num_poses_ + 2; ++b) {
            if (!jacobians[b]) {
                continue;
            }
            const int cols = parameter_block_sizes()[static_cast<int>(b)];
            const int rows = num_residuals();
            Eigen::Map<Eigen::Matrix<double, Eigen::Dynamic, Eigen::Dynamic, Eigen::RowMajor>> j(
                jacobians[b], rows, cols);
            j.setZero();
        }
    };

    Vector3d n_w;
    double d_w = 0.0;
    if (!fitPlanePca(points_w, n_w, d_w)) {
        for (int r = 0; r < num_residuals(); ++r) {
            residuals[r] = 0.0;
        }
        zero_jacs();
        return true;
    }

    std::vector<double> eps(num_points_);
    double gamma = 0.0;
    for (size_t i = 0; i < num_points_; ++i) {
        eps[i] = n_w.dot(points_w[i]) + d_w;
        gamma += eps[i] * eps[i];
    }
    gamma /= static_cast<double>(num_points_);

    if (mode_ == BaResidualMode::StackedEps) {
        for (size_t i = 0; i < num_points_; ++i) {
            residuals[i] = sqrt_info_ * eps[i];
        }
    } else if (mode_ == BaResidualMode::SqrtGamma) {
        residuals[0] = sqrt_info_ * std::sqrt(std::max(gamma, 0.0));
    } else {
        residuals[0] = sqrt_info_ * gamma;
    }

    if (!jacobians) {
        return true;
    }

    zero_jacs();

    if (mode_ == BaResidualMode::StackedEps) {
        // Omit ∂(n,d)/∂state (paper-style). Residual i depends analytically on pose of
        // point i (+ extrinsic/td). Multi-state coupling enters via re-fit residual values.
        for (size_t i = 0; i < num_points_; ++i) {
            const size_t pi = static_cast<size_t>(pose_index_[i]);
            Eigen::Matrix<double, 1, 3> Jp = sqrt_info_ * n_w.transpose();
            Vector3d p_bb                 = R_b_bb_list[pi] * p_b[i];

            if (jacobians[pi]) {
                Eigen::Map<Eigen::Matrix<double, Eigen::Dynamic, 7, Eigen::RowMajor>> jaco(
                    jacobians[pi], num_residuals(), 7);
                jaco.block<1, 3>(static_cast<int>(i), 0) = Jp;
                jaco.block<1, 3>(static_cast<int>(i), 3) = -Jp * R_w_b_list[pi] * Rotation::skewSymmetric(p_bb);
            }
            if (jacobians[num_poses_]) {
                Eigen::Map<Eigen::Matrix<double, Eigen::Dynamic, 7, Eigen::RowMajor>> jaco(
                    jacobians[num_poses_], num_residuals(), 7);
                jaco.block<1, 3>(static_cast<int>(i), 0) = Jp * R_w_bb[pi];
                jaco.block<1, 3>(static_cast<int>(i), 3) =
                    -Jp * R_w_bb[pi] * R_b_l * Rotation::skewSymmetric(points_lidar_[i]);
            }
            if (jacobians[num_poses_ + 1]) {
                Vector3d dp_dtd = R_w_b_list[pi] * Rotation::skewSymmetric(omega_[i]) * p_b[i] + vel_[i];
                jacobians[num_poses_ + 1][i] = (Jp * dp_dtd)(0);
            }
        }
        return true;
    }

    // Scalar Γ / √Γ
    const double sqrt_gamma  = std::sqrt(std::max(gamma, 0.0));
    const double inv_n       = 1.0 / static_cast<double>(num_points_);
    double dres_dgamma       = sqrt_info_;
    if (mode_ == BaResidualMode::SqrtGamma) {
        dres_dgamma = sqrt_info_ * 0.5 / std::max(sqrt_gamma, 1e-4);
    }

    for (size_t i = 0; i < num_points_; ++i) {
        const size_t pi = static_cast<size_t>(pose_index_[i]);
        if (!jacobians[pi]) {
            continue;
        }
        Eigen::Map<Eigen::Matrix<double, 1, 7, Eigen::RowMajor>> jaco(jacobians[pi]);
        Eigen::Matrix<double, 1, 3> Jp = (2.0 * inv_n * eps[i] * dres_dgamma) * n_w.transpose();
        Vector3d p_bb                 = R_b_bb_list[pi] * p_b[i];
        jaco.block<1, 3>(0, 0) += Jp;
        jaco.block<1, 3>(0, 3) += -Jp * R_w_b_list[pi] * Rotation::skewSymmetric(p_bb);
    }

    if (jacobians[num_poses_]) {
        Eigen::Map<Eigen::Matrix<double, 1, 7, Eigen::RowMajor>> jaco(jacobians[num_poses_]);
        Eigen::Matrix<double, 1, 3> j_p = Eigen::Matrix<double, 1, 3>::Zero();
        Eigen::Matrix<double, 1, 3> j_r = Eigen::Matrix<double, 1, 3>::Zero();
        for (size_t i = 0; i < num_points_; ++i) {
            const size_t pi                = static_cast<size_t>(pose_index_[i]);
            Eigen::Matrix<double, 1, 3> Jp = (2.0 * inv_n * eps[i] * dres_dgamma) * n_w.transpose();
            j_p += Jp * R_w_bb[pi];
            j_r += -Jp * R_w_bb[pi] * R_b_l * Rotation::skewSymmetric(points_lidar_[i]);
        }
        jaco.block<1, 3>(0, 0) = j_p;
        jaco.block<1, 3>(0, 3) = j_r;
    }

    if (jacobians[num_poses_ + 1]) {
        double j_td = 0.0;
        for (size_t i = 0; i < num_points_; ++i) {
            const size_t pi                = static_cast<size_t>(pose_index_[i]);
            Eigen::Matrix<double, 1, 3> Jp = (2.0 * inv_n * eps[i] * dres_dgamma) * n_w.transpose();
            Vector3d dp_dtd = R_w_b_list[pi] * Rotation::skewSymmetric(omega_[i]) * p_b[i] + vel_[i];
            j_td += (Jp * dp_dtd)(0);
        }
        jacobians[num_poses_ + 1][0] = j_td;
    }

    return true;
}

bool LidarBaFactor::diagnoseH1(double const *const *parameters, BaH1Sample &out) const {
    out            = BaH1Sample{};
    out.mode       = static_cast<int>(mode_);
    out.num_points = static_cast<int>(num_points_);
    out.sqrt_info  = sqrt_info_;

    const int nres = num_residuals();
    std::vector<double> residuals(static_cast<size_t>(nres), 0.0);
    std::vector<std::vector<double>> jac_storage(num_poses_);
    std::vector<double *> jac_ptrs(num_poses_ + 2, nullptr);
    for (size_t b = 0; b < num_poses_; ++b) {
        jac_storage[b].assign(static_cast<size_t>(nres) * 7, 0.0);
        jac_ptrs[b] = jac_storage[b].data();
    }
    if (!Evaluate(parameters, residuals.data(), jac_ptrs.data())) {
        return false;
    }

    double r2 = 0.0;
    for (int i = 0; i < nres; ++i) {
        r2 += residuals[static_cast<size_t>(i)] * residuals[static_cast<size_t>(i)];
    }
    out.residual_norm = std::sqrt(r2);

    double j2 = 0.0;
    for (size_t b = 0; b < num_poses_; ++b) {
        for (double v : jac_storage[b]) {
            j2 += v * v;
        }
    }
    out.jac_fro = std::sqrt(j2);

    const double *extrinsic = parameters[num_poses_];
    const double td         = parameters[num_poses_ + 1][0];
    Vector3d t_b_l(extrinsic[0], extrinsic[1], extrinsic[2]);
    Quaterniond q_b_l(extrinsic[6], extrinsic[3], extrinsic[4], extrinsic[5]);
    Matrix3d R_b_l = q_b_l.toRotationMatrix();

    std::vector<Vector3d> points_w(num_points_);
    for (size_t i = 0; i < num_points_; ++i) {
        const size_t pi    = static_cast<size_t>(pose_index_[i]);
        const double *pose = parameters[pi];
        Vector3d t_w_b(pose[0], pose[1], pose[2]);
        Quaterniond q_w_b(pose[6], pose[3], pose[4], pose[5]);
        Matrix3d R_w_b  = q_w_b.toRotationMatrix();
        const double dt = td - td_ref_[i];
        Matrix3d R_b_bb = Matrix3d::Identity() + Rotation::skewSymmetric(omega_[i] * dt);
        Vector3d p_b    = R_b_l * points_lidar_[i] + t_b_l;
        points_w[i]     = (R_w_b * R_b_bb) * p_b + (t_w_b + vel_[i] * dt);
    }
    Vector3d n_w;
    double d_w = 0.0;
    if (!fitPlanePca(points_w, n_w, d_w)) {
        return true;
    }
    double sum_abs = 0.0;
    double max_abs = 0.0;
    double gamma   = 0.0;
    for (size_t i = 0; i < num_points_; ++i) {
        const double e = n_w.dot(points_w[i]) + d_w;
        const double a = std::fabs(e);
        sum_abs += a;
        max_abs = std::max(max_abs, a);
        gamma += e * e;
    }
    gamma /= static_cast<double>(num_points_);
    out.gamma        = gamma;
    out.mean_abs_eps = sum_abs / static_cast<double>(num_points_);
    out.max_abs_eps  = max_abs;
    return true;
}
