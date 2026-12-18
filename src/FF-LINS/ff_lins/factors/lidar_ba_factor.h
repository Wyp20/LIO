/*
 * BA-LINS multi-state relative BA factor.
 * Plane (n,d) re-fit by PCA each Evaluate (not frozen).
 *
 * Modes:
 *   Gamma      — scalar r = Γ/σ_Γ          (paper eqs. 9–10)
 *   SqrtGamma  — scalar r = √Γ/√σ_Γ        (conditioning ablation)
 *   StackedEps — N residuals r_i = ε_i/σ_ε (M3: same cost as N·Γ, J active at ε=0)
 */

#ifndef LIDAR_BA_FACTOR_H
#define LIDAR_BA_FACTOR_H

#include "common/types.h"

#include <ceres/ceres.h>

#include <vector>

enum class BaResidualMode {
    Gamma      = 0,
    SqrtGamma  = 1,
    StackedEps = 2,
};

struct BaH1Sample {
    double gamma{0};
    double mean_abs_eps{0};
    double max_abs_eps{0};
    double residual_norm{0}; // |r| (Γ) or ‖r‖₂ (stacked)
    double jac_fro{0};       // Frobenius of pose-block Jacobians
    double sqrt_info{0};
    int num_points{0};
    int mode{0};
};

class LidarBaFactor : public ceres::CostFunction {
public:
    // sigma: σ_Γ for Gamma/SqrtGamma; for StackedEps pass σ_Γ and factor derives σ_ε
    LidarBaFactor(const std::vector<Vector3d> &points_lidar, const std::vector<int> &pose_index,
                  const std::vector<Vector3d> &vel, const std::vector<Vector3d> &omega,
                  const std::vector<double> &td_ref, size_t num_poses, double sigma_gamma,
                  BaResidualMode mode = BaResidualMode::Gamma);

    bool Evaluate(double const *const *parameters, double *residuals, double **jacobians) const override;

    // H1 probe: Γ residual J∝ε near optimum. Call after 1st LM with current params.
    bool diagnoseH1(double const *const *parameters, BaH1Sample &out) const;

    BaResidualMode mode() const {
        return mode_;
    }
    size_t numPoints() const {
        return num_points_;
    }

private:
    void initParameterBlocks();
    void setWeight(double sigma_gamma);

    std::vector<Vector3d> points_lidar_;
    std::vector<int> pose_index_;
    std::vector<Vector3d> vel_;
    std::vector<Vector3d> omega_;
    std::vector<double> td_ref_;
    BaResidualMode mode_{BaResidualMode::Gamma};
    double sqrt_info_{1.0}; // multiplies Γ, √Γ, or ε depending on mode
    size_t num_poses_{0};
    size_t num_points_{0};
};

#endif
