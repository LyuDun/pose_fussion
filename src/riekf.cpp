#include "pose_fusion/riekf.hpp"

namespace pose_fusion {

void RIEKF::ResetAdaptiveNoises(const FilterOptions& options) {
    r_gnss_fix_ = Vec3(options.gnss_pos_noise * options.gnss_pos_noise,
                       options.gnss_pos_noise * options.gnss_pos_noise,
                       options.gnss_height_noise * options.gnss_height_noise);
    r_gnss_flt_ = Vec3(options.gnss_float_pos_noise * options.gnss_float_pos_noise,
                       options.gnss_float_pos_noise * options.gnss_float_pos_noise,
                       options.gnss_float_height_noise * options.gnss_float_height_noise);
    r_gnss_vel_ = options.gnss_vel_noise * options.gnss_vel_noise;
    r_odom_vx_ = options.odom_var * options.odom_var;
    r_mag_ = options.mag_noise * options.mag_noise;
    est_imu_dt_ = options.imu_dt;
    imu_dt_inited_ = false;
}

void RIEKF::SanitizeCovariance() {
    static constexpr double kMinDiag[15] = {
        1e-10, 1e-10, 1e-10, 1e-10, 1e-10, 1e-10, 1e-10, 1e-10, 1e-10,
        1e-12, 1e-12, 1e-12, 1e-12, 1e-12, 1e-12
    };
    static constexpr double kMaxDiag[15] = {
        4.0, 4.0, 4.0, 100.0, 100.0, 100.0, 1e6, 1e6, 1e6,
        0.25, 0.25, 0.25, 4.0, 4.0, 4.0
    };
    for (int i = 0; i < 15; ++i) {
        if (!std::isfinite(cov_(i, i))) cov_(i, i) = kMinDiag[i];
        cov_(i, i) = Clamp(cov_(i, i), kMinDiag[i], kMaxDiag[i]);
    }
    for (int r = 0; r < 15; ++r) {
        const double sr = std::sqrt(cov_(r, r));
        for (int c = r + 1; c < 15; ++c) {
            const double max_off = 0.99 * sr * std::sqrt(cov_(c, c));
            double v = 0.5 * (cov_(r, c) + cov_(c, r));
            if (!std::isfinite(v)) v = 0.0;
            v = Clamp(v, -max_off, max_off);
            cov_(r, c) = v;
            cov_(c, r) = v;
        }
    }
}

void RIEKF::UpdateAdaptiveVar(double& var, double post_resid, double post_cov_diag,
                              double alpha, double min_std, double max_std) {
    if (!std::isfinite(post_resid) || !std::isfinite(post_cov_diag)) return;
    const double sample = post_resid * post_resid + std::max(0.0, post_cov_diag);
    const double updated = alpha * var + (1.0 - alpha) * sample;
    var = Clamp(updated, min_std * min_std, max_std * max_std);
}

namespace {

// 累加 3x3 块矩阵与 3x15 行块乘积: dst[0..2, 0..14] += A[0..2, 0..2] * B[0..2, 0..14]
inline void MulAddBlock3x15(double* dst, int dst_r0, const Mat3& A, const double* src, int src_r0) {
    for (int r = 0; r < 3; ++r) {
        const double a0 = A(r, 0), a1 = A(r, 1), a2 = A(r, 2);
        double* drow = dst + (dst_r0 + r) * 15;
        const double* s0 = src + (src_r0 + 0) * 15;
        const double* s1 = src + (src_r0 + 1) * 15;
        const double* s2 = src + (src_r0 + 2) * 15;
        for (int c = 0; c < 15; ++c) {
            drow[c] += a0 * s0[c] + a1 * s1[c] + a2 * s2[c];
        }
    }
}

// 累加 3x3 块矩阵乘转置: out[r0..r0+2, c0..c0+2] += T[r0..r0+2, tc0..tc0+2] * F^T
inline void MulAddBlock3x3T(double* out, int r0, int c0, const double* T, int tc0, const Mat3& F) {
    for (int r = 0; r < 3; ++r) {
        const double* trow = T + (r0 + r) * 15 + tc0;
        const double t0 = trow[0], t1 = trow[1], t2 = trow[2];
        double* orow = out + (r0 + r) * 15 + c0;
        orow[0] += t0 * F(0, 0) + t1 * F(0, 1) + t2 * F(0, 2);
        orow[1] += t0 * F(1, 0) + t1 * F(1, 1) + t2 * F(1, 2);
        orow[2] += t0 * F(2, 0) + t1 * F(2, 1) + t2 * F(2, 2);
    }
}

inline void AddBlock3x3(double* out, int r0, int c0, const double* T, int tc0, double scale = 1.0) {
    for (int r = 0; r < 3; ++r) {
        const double* trow = T + (r0 + r) * 15 + tc0;
        double* orow = out + (r0 + r) * 15 + c0;
        orow[0] += scale * trow[0];
        orow[1] += scale * trow[1];
        orow[2] += scale * trow[2];
    }
}

}  // namespace

template <int M>
bool RIEKF::ApplyUpdate(const Mat<M, 15>& H, const Mat<M, 1>& innov, const Mat<M, M>& R_mat,
                        Mat<M, 1>* post_cov_diag_out, bool allow_pos_update) {
    // 1) 提取 H 的非零列索引（通常仅 3~6 列，避免无效乘零）
    int nz[15];
    int n_nz = 0;
    for (int c = 0; c < 15; ++c) {
        for (int m = 0; m < M; ++m) {
            if (H(m, c) != 0.0) {
                nz[n_nz++] = c;
                break;
            }
        }
    }

    // 2) 稀疏计算 PHt = cov_ * H^T 与 S = H * PHt + R
    Mat<15, M> PHt;
    for (int r = 0; r < 15; ++r) {
        for (int m = 0; m < M; ++m) {
            double s = 0.0;
            for (int i = 0; i < n_nz; ++i) {
                const int k = nz[i];
                s += cov_(r, k) * H(m, k);
            }
            PHt(r, m) = s;
        }
    }

    Mat<M, M> S = R_mat;
    for (int m1 = 0; m1 < M; ++m1) {
        for (int m2 = 0; m2 < M; ++m2) {
            double s = S(m1, m2);
            for (int i = 0; i < n_nz; ++i) {
                const int k = nz[i];
                s += H(m1, k) * PHt(k, m2);
            }
            S(m1, m2) = s;
        }
    }
    if (!S.AllFinite()) return false;

    Mat<M, M> S_inv;
    if (!InvertSmall<M>(S, S_inv, 1e-18)) return false;

    Mat<15, M> K = PHt * S_inv;
    if (!allow_pos_update) {
        for (int m = 0; m < M; ++m) {
            K(6, m) = 0.0;
            K(7, m) = 0.0;
            K(8, m) = 0.0;
        }
    }
    const Vec15 dx = K * innov;
    if (!K.AllFinite() || !dx.AllFinite()) return false;

    // 3) 代数等价的稀疏 Joseph 协方差更新: P+ = P - K*(PHt)^T - PHt*K^T + K*(S*K^T)
    Mat<M, 15> SKt;
    for (int m = 0; m < M; ++m) {
        for (int c = 0; c < 15; ++c) {
            double s = 0.0;
            for (int j = 0; j < M; ++j) s += S(m, j) * K(c, j);
            SKt(m, c) = s;
        }
    }

    Mat15 new_cov;
    for (int r = 0; r < 15; ++r) {
        for (int c = r; c < 15; ++c) {
            double val = cov_(r, c);
            for (int m = 0; m < M; ++m) {
                val += -K(r, m) * PHt(c, m) - PHt(r, m) * K(c, m) + K(r, m) * SKt(m, c);
            }
            new_cov(r, c) = val;
            new_cov(c, r) = val;
        }
    }
    if (!new_cov.AllFinite()) return false;

    const Vec3 dphi(dx(0, 0), dx(1, 0), dx(2, 0));
    const Vec3 dv(dx(3, 0), dx(4, 0), dx(5, 0));
    const Vec3 dp(dx(6, 0), dx(7, 0), dx(8, 0));

    const SO3 dR = SO3::Exp(dphi);
    const Mat3 Jl = SO3::LeftJacobian(dphi);

    const SO3 new_R = dR * R_;
    const Vec3 new_v = dR * v_ + MatVec(Jl, dv);
    const Vec3 new_p = p_ + dp;  // 原点无关的加法位置更新，彻底消除距原点距离对姿态的虚假杠杆耦合
    if (!new_v.AllFinite() || !new_p.AllFinite()) return false;

    R_ = new_R;
    v_ = new_v;
    p_ = new_p;

    if (options_.update_bias_gyro) {
        bg_.x = Clamp(bg_.x + dx(9, 0), -0.5, 0.5);
        bg_.y = Clamp(bg_.y + dx(10, 0), -0.5, 0.5);
        bg_.z = Clamp(bg_.z + dx(11, 0), -0.5, 0.5);
    }
    if (options_.update_bias_acce && current_time_ >= shock_until_) {
        ba_.x = Clamp(ba_.x + dx(12, 0), -2.0, 2.0);
        ba_.y = Clamp(ba_.y + dx(13, 0), -2.0, 2.0);
        ba_.z = Clamp(ba_.z + dx(14, 0), -2.0, 2.0);
    }

    cov_ = new_cov;
    SanitizeCovariance();

    if (post_cov_diag_out) {
        for (int m = 0; m < M; ++m) {
            double diag = 0.0;
            for (int i = 0; i < n_nz; ++i) {
                const int r = nz[i];
                double hr = H(m, r);
                double row_dot = 0.0;
                for (int j = 0; j < n_nz; ++j) {
                    const int c = nz[j];
                    row_dot += cov_(r, c) * H(m, c);
                }
                diag += hr * row_dot;
            }
            (*post_cov_diag_out)(m, 0) = diag;
        }
    }
    return true;
}

void RIEKF::Init(const FilterOptions& options, const Vec3& init_bg, const Vec3& init_ba,
                 const Vec3& gravity, const SO3& init_R, bool has_initial_yaw,
                 double rp_std_deg) {
    options_ = options;
    ResetAdaptiveNoises(options_);

    bg_ = init_bg;
    ba_ = init_ba;
    g_ = gravity;
    R_ = init_R;
    v_.SetZero();
    p_.SetZero();
    last_gyro_unbiased_.SetZero();

    cov_.SetZero();
    const double rp_var = std::pow(rp_std_deg * kDeg2Rad, 2);
    const double yaw_var = has_initial_yaw ? std::pow(20.0 * kDeg2Rad, 2)
                                           : std::pow(90.0 * kDeg2Rad, 2);
    cov_(0, 0) = rp_var;
    cov_(1, 1) = rp_var;
    cov_(2, 2) = yaw_var;
    cov_.AddDiagBlock3(3, 3, 0.01);
    cov_.AddDiagBlock3(6, 6, 0.01);
    cov_.AddDiagBlock3(9, 9, options_.init_bg_std * options_.init_bg_std);
    cov_.AddDiagBlock3(12, 12, 0.15 * 0.15);

    first_gnss_ = true;
    time_inited_ = false;
    gnss_reject_streak_ = 0;
    has_gnss_accept_time_ = false;
    has_prev_imu_step_ = false;
    prev_dtheta_.SetZero();
    prev_dv_b_.SetZero();
    prev_raw_acce_.SetZero();
    prev_raw_gyro_.SetZero();
    shock_until_ = -1e9;
}

bool RIEKF::Predict(const ImuData& imu, double odom_lin_accel_x) {
    if (!time_inited_) {
        current_time_ = imu.t;
        time_inited_ = true;
        return false;
    }

    const double dt = imu.t - current_time_;
    if (dt <= 1e-6) return false;

    if (dt < 0.25) {
        if (!imu_dt_inited_) {
            est_imu_dt_ = dt;
            imu_dt_inited_ = true;
        } else {
            est_imu_dt_ = 0.98 * est_imu_dt_ + 0.02 * dt;
        }
        options_.max_imu_dt = Clamp(10.0 * est_imu_dt_, 0.50, 1.0);
    }

    if (dt > options_.max_imu_dt) {
        if (dt < 1.0) {
            p_ += v_ * dt;
        } else {
            v_.SetZero();
        }
        current_time_ = imu.t;
        const double rp_inf = std::min(0.25, 0.02 * dt);
        const double yaw_inf = std::min(1.5, 0.08 * dt);
        cov_(0, 0) += rp_inf;
        cov_(1, 1) += rp_inf;
        cov_(2, 2) += yaw_inf;
        cov_.AddDiagBlock3(3, 3, std::min(1.0, 0.10 * dt));
        cov_.AddDiagBlock3(6, 6, std::min(10.0, 0.25 * dt));
        SanitizeCovariance();
        has_prev_imu_step_ = false;
        return false;
    }

    const Vec3 omega = imu.gyro - bg_;
    const Vec3 acce_b = imu.acce - ba_;
    const Vec3 prev_omega = last_gyro_unbiased_;
    last_gyro_unbiased_ = omega;

    // 饱和 / 剧烈机械冲击检测（冻结加计零偏学习并临时膨胀过程噪声）
    const bool is_clip = (std::fabs(imu.acce.x) > options_.imu_clip_acce_thresh) ||
                         (std::fabs(imu.acce.y) > options_.imu_clip_acce_thresh) ||
                         (std::fabs(imu.acce.z) > options_.imu_clip_acce_thresh) ||
                         (imu.acce.Norm() > 85.0);
    const bool is_shock = is_clip || (has_prev_imu_step_ && dt < 0.2 &&
                                      ((imu.acce - prev_raw_acce_).Norm() > options_.imu_shock_da_thresh ||
                                       (imu.gyro - prev_raw_gyro_).Norm() > options_.imu_shock_dg_thresh));
    if (is_shock) {
        shock_until_ = std::max(shock_until_, imu.t + 0.5);
    }

    const SO3 R_old = R_;
    const Vec3 v_old = v_;
    const Vec3 p_old = p_;

    // 二阶圆锥误差 (Coning) 与划桨误差 (Sculling) 补偿积分（饱和/冲击时抑制虚假过载积分）
    Vec3 acce_eff = acce_b;
    const bool is_gap_alias = (!is_clip && dt > 0.20);
    if (is_clip || is_gap_alias) {
        // 加速度计量程饱和或超 200ms 丢包混叠时禁止积分单点虚假过载，保留陀螺积分并以等速滑行由轮速/GNSS锚定
        acce_eff = -(R_old.Inverse() * g_);
    } else if (is_shock) {
        const Vec3 a_lin = R_old * acce_b + g_;
        const double a_lin_n = a_lin.Norm();
        if (a_lin_n > 25.0) {
            acce_eff = R_old.Inverse() * (a_lin * (25.0 / a_lin_n) - g_);
        }
    }
    const Vec3 omega_eff = (is_gap_alias && has_prev_imu_step_) ? ((prev_omega + omega) * 0.5) : omega;
    const Vec3 dtheta = omega_eff * dt;
    const Vec3 dv_b = acce_eff * dt;
    SO3 new_R;
    Vec3 new_v;
    Vec3 new_p;
    if (has_prev_imu_step_ && dt < 0.1 && !is_shock) {
        const Vec3 dtheta_eff = dtheta + prev_dtheta_.Cross(dtheta) * (1.0 / 12.0);
        const Vec3 dv_b_eff = dv_b + dtheta.Cross(dv_b) * 0.5 +
                              (prev_dtheta_.Cross(dv_b) + prev_dv_b_.Cross(dtheta)) * (1.0 / 12.0);
        new_R = R_old * SO3::Exp(dtheta_eff);
        const Vec3 dv_w = R_old * dv_b_eff + g_ * dt;
        new_v = v_old + dv_w;
        new_p = p_old + v_old * dt + dv_w * (0.5 * dt);
    } else {
        new_R = R_old * SO3::Exp(dtheta);
        const Vec3 a_w = 0.5 * (R_old * acce_eff + new_R * acce_eff) + g_;
        new_v = v_old + a_w * dt;
        new_p = p_old + v_old * dt + a_w * (0.5 * dt * dt);
    }
    if (!new_v.AllFinite() || !new_p.AllFinite()) {
        current_time_ = imu.t;
        return false;
    }

    const double h = 0.5 * dt * dt;
    const Mat3 Rm = R_old.Matrix();
    const Mat3 G_hat = SO3::Hat(g_);
    const Mat3 V_hat = SO3::Hat(v_old);
    const Mat3 VRm = V_hat * Rm;
    const Mat3 GRm = G_hat * Rm;

    // 原点无关位置 + 右不变姿态/速度 的精确稀疏块 Phi = I + A*dt + 0.5*A^2*dt^2
    // （注：A^2 中 F23 = (-V)(-R) + I(-V*R) = 0 精确抵消，且无任何 P_hat 项）
    const Mat3 F03 = Rm * -dt;
    const Mat3 F10 = G_hat * dt;
    const Mat3 F13 = VRm * -dt + GRm * -h;
    const Mat3 F20 = V_hat * -dt + G_hat * h;
    const Mat3 F24 = Rm * -h;

    // 合并过程噪声: Phi*(P + Qc*dt)*Phi^T（仅一次稀疏夹心乘法，且无 ||p||^2 噪声泄漏）
    const double shock_scale = is_shock ? 4.0 : 1.0;
    const double a_excess = std::fabs(acce_eff.Norm() - g_.Norm());
    const double a_lin_excess = std::max(0.0, (R_old * acce_eff + g_).Norm() - 2.0);
    const double rate_vib = (dt > 0.05) ? std::sqrt(dt / 0.04) : 1.0;
    double eff_acce_std = std::max(options_.acce_var * rate_vib,
                                   0.35 * std::max(a_excess, a_lin_excess));
    if (is_gap_alias) {
        eff_acce_std = std::max(eff_acce_std, 1.5);
    }
    const double sg2_dt = options_.gyro_var * options_.gyro_var * dt * shock_scale;
    const double sa2_dt = eff_acce_std * eff_acce_std * dt * shock_scale;
    const double sbg2_dt = options_.bias_gyro_var * options_.bias_gyro_var * dt;
    const double sba2_dt = options_.bias_acce_var * options_.bias_acce_var * dt;

    Mat15 M = cov_;
    M.AddDiagBlock3(0, 0, sg2_dt);
    if (is_gap_alias) {
        const double dgz = has_prev_imu_step_ ? std::fabs(omega.z - prev_omega.z) : std::fabs(omega.z);
        const double gap_yaw_std = Clamp(0.5 * dgz * dt + 0.15 * dt, 0.05, 0.35);
        M(2, 2) += gap_yaw_std * gap_yaw_std;
    }
    const Mat3 Q03 = V_hat * -sg2_dt;
    const Mat3 Q33 = (V_hat * V_hat.Transpose()) * sg2_dt;
    for (int r = 0; r < 3; ++r) {
        for (int c = 0; c < 3; ++c) {
            M(r, 3 + c) += Q03(r, c);
            M(3 + r, c) += Q03(c, r);
            M(3 + r, 3 + c) += Q33(r, c);
        }
    }
    M.AddDiagBlock3(3, 3, sa2_dt);
    M.AddDiagBlock3(6, 6, 1e-4 * dt);  // 1 cm/sqrt(s) 物理位置过程噪声（统计校准且防静态协方差塌缩）
    M.AddDiagBlock3(9, 9, sbg2_dt);
    M.AddDiagBlock3(12, 12, sba2_dt);

    // 1) T = Phi * M（行块 3, 4 保持 M 不变，F23 == 0）
    Mat15 T = M;
    MulAddBlock3x15(T.d, 0, F03, M.d, 9);
    MulAddBlock3x15(T.d, 3, F10, M.d, 0);
    MulAddBlock3x15(T.d, 3, F13, M.d, 9);
    MulAddBlock3x15(T.d, 3, F03, M.d, 12);
    MulAddBlock3x15(T.d, 6, F20, M.d, 0);
    for (int r = 0; r < 3; ++r) {
        double* dst = T.d + (6 + r) * 15;
        const double* src = M.d + (3 + r) * 15;
        for (int c = 0; c < 15; ++c) dst[c] += dt * src[c];
    }
    MulAddBlock3x15(T.d, 6, F24, M.d, 12);

    // 2) new_cov = T * Phi^T（仅计算上三角 3x3 块并镜像对称，F23 == 0）
    Mat15 new_cov = T;
    MulAddBlock3x3T(new_cov.d, 0, 0, T.d, 9, F03);
    MulAddBlock3x3T(new_cov.d, 0, 3, T.d, 0, F10);
    MulAddBlock3x3T(new_cov.d, 0, 3, T.d, 9, F13);
    MulAddBlock3x3T(new_cov.d, 0, 3, T.d, 12, F03);
    MulAddBlock3x3T(new_cov.d, 0, 6, T.d, 0, F20);
    AddBlock3x3(new_cov.d, 0, 6, T.d, 3, dt);
    MulAddBlock3x3T(new_cov.d, 0, 6, T.d, 12, F24);

    MulAddBlock3x3T(new_cov.d, 3, 3, T.d, 0, F10);
    MulAddBlock3x3T(new_cov.d, 3, 3, T.d, 9, F13);
    MulAddBlock3x3T(new_cov.d, 3, 3, T.d, 12, F03);
    MulAddBlock3x3T(new_cov.d, 3, 6, T.d, 0, F20);
    AddBlock3x3(new_cov.d, 3, 6, T.d, 3, dt);
    MulAddBlock3x3T(new_cov.d, 3, 6, T.d, 12, F24);

    MulAddBlock3x3T(new_cov.d, 6, 6, T.d, 0, F20);
    AddBlock3x3(new_cov.d, 6, 6, T.d, 3, dt);
    MulAddBlock3x3T(new_cov.d, 6, 6, T.d, 12, F24);

    // 仅对称化 3 个被更新的对角 3x3 块，并将上三角直接镜像至下三角（下三角未参与 MulAddBlock3x3T）
    const int diag_blocks[3] = {0, 3, 6};
    for (int b = 0; b < 3; ++b) {
        const int r0 = diag_blocks[b];
        for (int r = r0; r < r0 + 3; ++r) {
            for (int c = r + 1; c < r0 + 3; ++c) {
                const double avg = 0.5 * (new_cov(r, c) + new_cov(c, r));
                new_cov(r, c) = avg;
                new_cov(c, r) = avg;
            }
        }
    }
    for (int r = 0; r < 15; ++r) {
        for (int c = r + 1; c < 15; ++c) {
            new_cov(c, r) = new_cov(r, c);
        }
    }
    if (!new_cov.AllFinite()) {
        current_time_ = imu.t;
        return false;
    }

    R_ = new_R;
    v_ = new_v;
    p_ = new_p;
    cov_ = new_cov;
    SanitizeCovariance();
    current_time_ = imu.t;

    if (!is_shock) {
        prev_dtheta_ = dtheta;
        prev_dv_b_ = dv_b;
        prev_raw_acce_ = imu.acce;
        prev_raw_gyro_ = imu.gyro;
        has_prev_imu_step_ = true;
    }

    if (options_.enable_gravity_update && imu.t >= shock_until_) {
        ObserveGravity(imu.acce, omega, odom_lin_accel_x);
    }
    return true;
}

bool RIEKF::ObserveGravity(const Vec3& raw_acce, const Vec3& omega, double odom_lin_accel_x) {
    const double g_norm = g_.Norm();
    if (g_norm < 1.0) return false;

    const Vec3 v_b = R_.Inverse() * v_;
    const Vec3 accel = raw_acce - ba_ - omega.Cross(v_b) -
                       Vec3(Clamp(odom_lin_accel_x, -3.0, 3.0), 0.0, 0.0);
    const double a_norm = accel.Norm();
    const double a_err = std::fabs(a_norm - g_norm);
    if (a_norm < 1.0 || a_err > options_.gravity_max_acc_err || omega.Norm() > options_.gravity_max_gyro) {
        return false;
    }

    const Vec3 u_meas = accel * (1.0 / a_norm);
    const Vec3 u_w = g_ * (-1.0 / g_norm);
    const Vec3 innov_v = R_ * u_meas - u_w;

    Mat3x15 H;
    H.SetBlock(0, 0, SO3::Hat(u_w));

    Mat<3, 1> innov;
    innov(0, 0) = innov_v.x;
    innov(1, 0) = innov_v.y;
    innov(2, 0) = innov_v.z;

    const double sigma = options_.gravity_obs_noise * (1.0 + 3.0 * a_err);
    const Mat3 R_mat = Mat3::Identity() * (sigma * sigma);
    return ApplyUpdate<3>(H, innov, R_mat, nullptr);
}

bool RIEKF::ObserveWheelSpeed(const OdomData& odom, double odom_scale,
                              double extra_noise_scale, bool allow_adapt,
                              const Vec3& odom_lever_arm, bool allow_hard_reject) {
    const Vec3 z_vb(odom_scale * odom.vx, 0.0, 0.0);
    const Vec3 v_b = R_.Inverse() * v_ + last_gyro_unbiased_.Cross(odom_lever_arm);
    const Vec3 innov_v = z_vb - v_b;

    Mat3x15 H;
    H.SetBlock(0, 3, R_.Matrix().Transpose());
    if (odom_lever_arm.SquaredNorm() > 1e-8) {
        H.SetBlock(0, 9, SO3::Hat(odom_lever_arm));
    }

    const double ns = std::max(1.0, extra_noise_scale);
    const double ns2 = ns * ns;
    Mat3 R_mat;
    const double lat_ns = std::min(ns, 2.5);
    R_mat(0, 0) = r_odom_vx_ * ns2;
    R_mat(1, 1) = options_.odom_lat_noise * options_.odom_lat_noise * (lat_ns * lat_ns);
    R_mat(2, 2) = options_.odom_vert_noise * options_.odom_vert_noise;

    Mat<3, 1> innov;
    innov(0, 0) = innov_v.x;
    innov(1, 0) = innov_v.y;
    innov(2, 0) = innov_v.z;

    const Mat3 S = H * (cov_ * H.Transpose()) + R_mat;
    Mat3 S_inv;
    if (!S.AllFinite() || !Invert3(S, S_inv, 1e-18)) return false;

    (void)allow_hard_reject;
    const double d2 = (innov.Transpose() * (S_inv * innov))(0, 0);
    if (!std::isfinite(d2)) return false;

    bool huber_scaled = false;
    if (d2 > options_.odom_chi2_thresh) {
        R_mat *= std::min(d2 / options_.odom_chi2_thresh, 25.0);
        huber_scaled = true;
    }

    Mat<3, 1> post_cov_diag;
    if (!ApplyUpdate<3>(H, innov, R_mat, &post_cov_diag)) return false;

    if (options_.enable_adaptive_noise && allow_adapt && !huber_scaled && ns <= 1.05 &&
        std::fabs(odom.vx) > 0.05) {
        const Vec3 post_vb = R_.Inverse() * v_ + last_gyro_unbiased_.Cross(odom_lever_arm);
        UpdateAdaptiveVar(r_odom_vx_, z_vb.x - post_vb.x, post_cov_diag(0, 0),
                          options_.adaptive_alpha_odom,
                          options_.odom_vx_std_min, options_.odom_vx_std_max);
    }
    return true;
}

bool RIEKF::ObserveNonHolonomic(double lat_noise, double vert_noise) {
    // 水平速度接近零时运动方向不可观测，跳过侧向 NHC 以免与 GNSS 噪声耦合扭转航向
    if (v_.x * v_.x + v_.y * v_.y < 0.35 * 0.35) return false;
    const Vec3 v_b = R_.Inverse() * v_;
    Mat<2, 1> innov;
    innov(0, 0) = -v_b.y;
    innov(1, 0) = -v_b.z;

    Mat2x15 H;
    const Mat3 Rt = R_.Matrix().Transpose();
    for (int c = 0; c < 3; ++c) {
        H(0, 3 + c) = Rt(1, c);
        H(1, 3 + c) = Rt(2, c);
    }

    Mat2 R_mat;
    R_mat(0, 0) = lat_noise * lat_noise;
    R_mat(1, 1) = vert_noise * vert_noise;

    // 卡方门控：航向未对齐或侧滑明显时放弃 NHC，防止无轮速模式下强行拉偏速度与位置对抗 GNSS
    const Mat2 S = H * (cov_ * H.Transpose()) + R_mat;
    Mat2 S_inv;
    if (!S.AllFinite() || !Invert2(S, S_inv, 1e-18)) return false;
    const double d2 = (innov.Transpose() * (S_inv * innov))(0, 0);
    if (!std::isfinite(d2) || d2 > options_.odom_chi2_thresh) return false;

    return ApplyUpdate<2>(H, innov, R_mat, nullptr);
}

bool RIEKF::ObserveZeroVelocity() {
    const Vec3 innov_v = -(R_.Inverse() * v_);
    Mat3x15 H;
    H.SetBlock(0, 3, R_.Matrix().Transpose());

    Mat<3, 1> innov;
    innov(0, 0) = innov_v.x;
    innov(1, 0) = innov_v.y;
    innov(2, 0) = innov_v.z;

    const double r = options_.zupt_vel_noise * options_.zupt_vel_noise;
    return ApplyUpdate<3>(H, innov, Mat3::Identity() * r, nullptr);
}

bool RIEKF::ObserveZeroAngularRate(const Vec3& raw_gyro) {
    const Vec3 innov_v = raw_gyro - bg_;
    // 放宽至 0.08 rad/s，支持 0s 动态冷启动下静止时在线估计较大未知陀螺零偏
    if (innov_v.Norm() > 0.08) return false;

    Mat3x15 H;
    H.SetBlock(0, 9, Mat3::Identity());

    Mat<3, 1> innov;
    innov(0, 0) = innov_v.x;
    innov(1, 0) = innov_v.y;
    innov(2, 0) = innov_v.z;

    const double r = options_.zaru_gyro_noise * options_.zaru_gyro_noise;
    return ApplyUpdate<3>(H, innov, Mat3::Identity() * r, nullptr);
}

bool RIEKF::ObserveGps(const Vec3& z_ant_enu, double t, const Vec3& lever_arm,
                       bool is_float, double max_expected_speed,
                       double extra_noise_scale, bool allow_adapt,
                       double max_pos_step, bool yaw_locked) {
    if (!z_ant_enu.AllFinite()) return false;

    if (first_gnss_) {
        if (is_float) return false;
        p_ = z_ant_enu - R_ * lever_arm;
        first_gnss_ = false;
        gnss_reject_streak_ = 0;
        last_gnss_accept_time_ = t;
        has_gnss_accept_time_ = true;
        return true;
    }

    const Vec3 r_lever = R_ * lever_arm;
    const Vec3 p_ant_pred = p_ + r_lever;
    const Vec3 innov_v = z_ant_enu - p_ant_pred;

    // 仅物理天线杆臂 r_lever 与姿态耦合，完全与地图原点距离无关
    Mat3x15 H;
    if (yaw_locked) {
        H.SetBlock(0, 0, SO3::Hat(r_lever) * -1.0);
    }
    H.SetBlock(0, 6, Mat3::Identity());

    const double ns = std::max(1.0, extra_noise_scale);
    const double ns2 = ns * ns;
    const Vec3& r_vec = is_float ? r_gnss_flt_ : r_gnss_fix_;
    Mat3 R_mat;
    R_mat(0, 0) = r_vec.x * ns2;
    R_mat(1, 1) = r_vec.y * ns2;
    R_mat(2, 2) = r_vec.z * ns2;

    const double dt_g = has_gnss_accept_time_ ? (t - last_gnss_accept_time_) : 1.0;
    const double eff_spd = std::max(0.8, std::min(options_.max_robot_speed, max_expected_speed));
    const double max_jump = (dt_g > 0.0 && dt_g < 10.0) ? std::max(2.5, 2.5 * eff_spd * dt_g)
                                                       : std::max(10.0, 2.5 * eff_spd * 10.0);

    Mat<3, 1> innov;
    innov(0, 0) = innov_v.x;
    innov(1, 0) = innov_v.y;
    innov(2, 0) = innov_v.z;

    const Mat15x3 PHt = cov_ * H.Transpose();
    const Mat3 S = H * PHt + R_mat;
    Mat3 S_inv;
    if (!S.AllFinite() || !Invert3(S, S_inv, 1e-18)) return false;

    const double d2 = (innov.Transpose() * (S_inv * innov))(0, 0);
    const double chi2_th = is_float ? options_.gnss_float_chi2_thresh : options_.gnss_chi2_thresh;
    const bool jump_outlier = (innov_v.Head2().Norm() > max_jump);

    if (!std::isfinite(d2) || jump_outlier) {
        if (is_float) return false;
        if (gnss_reject_streak_ > 0 && (z_ant_enu - last_rejected_gnss_).Head2().Norm() < 2.0) {
            ++gnss_reject_streak_;
        } else {
            gnss_reject_streak_ = 1;
        }
        last_rejected_gnss_ = z_ant_enu;

        if (gnss_reject_streak_ >= 5) {
            p_ = z_ant_enu - R_ * lever_arm;
            cov_.SetBlock(6, 6, Mat3::Identity() * 0.25);
            gnss_reject_streak_ = 0;
            last_gnss_accept_time_ = t;
            has_gnss_accept_time_ = true;
            return true;
        }
        return false;
    }

    bool huber_scaled = false;
    if (d2 > chi2_th) {
        if (is_float) return false;
        // 真正 Huber 核按 sqrt(d2/chi2) 膨胀 R（而非 d2/chi2 导致卡尔曼增益塌缩锁死）
        R_mat *= std::min(10.0, std::sqrt(d2 / chi2_th));
        huber_scaled = true;
    }

    if (max_pos_step > 0.0 && !is_float) {
        for (int iter = 0; iter < 12; ++iter) {
            const Mat3 S_chk = H * PHt + R_mat;
            Mat3 S_chk_inv;
            if (!S_chk.AllFinite() || !Invert3(S_chk, S_chk_inv, 1e-18)) break;
            const Vec15 dx_chk = (PHt * S_chk_inv) * innov;
            if (!dx_chk.AllFinite()) break;
            const double step_xy = Vec2(dx_chk(6, 0), dx_chk(7, 0)).Norm();
            if (!std::isfinite(step_xy) || step_xy <= max_pos_step) break;
            const double ratio = step_xy / max_pos_step;
            R_mat *= Clamp(ratio * ratio * 1.15, 1.5, 100.0);
            huber_scaled = true;
            if (R_mat(0, 0) > 1e6) break;
        }
    }

    Mat<3, 1> post_cov_diag;
    if (!ApplyUpdate<3>(H, innov, R_mat, &post_cov_diag, true)) return false;

    gnss_reject_streak_ = 0;
    last_gnss_accept_time_ = t;
    has_gnss_accept_time_ = true;

    if (options_.enable_adaptive_noise && allow_adapt && !huber_scaled && ns <= 1.05) {
        const Vec3 post_ant = p_ + R_ * lever_arm;
        const Vec3 post_resid = z_ant_enu - post_ant;
        Vec3& target = is_float ? r_gnss_flt_ : r_gnss_fix_;
        const double xy_min = is_float ? options_.gnss_flt_xy_std_min : options_.gnss_fix_xy_std_min;
        const double xy_max = is_float ? options_.gnss_flt_xy_std_max : options_.gnss_fix_xy_std_max;
        const double z_min = is_float ? options_.gnss_flt_z_std_min : options_.gnss_fix_z_std_min;
        const double z_max = is_float ? options_.gnss_flt_z_std_max : options_.gnss_fix_z_std_max;
        UpdateAdaptiveVar(target.x, post_resid.x, post_cov_diag(0, 0), options_.adaptive_alpha_gnss, xy_min, xy_max);
        UpdateAdaptiveVar(target.y, post_resid.y, post_cov_diag(1, 0), options_.adaptive_alpha_gnss, xy_min, xy_max);
        UpdateAdaptiveVar(target.z, post_resid.z, post_cov_diag(2, 0), options_.adaptive_alpha_gnss, z_min, z_max);
    }
    return true;
}

bool RIEKF::ObserveGnssVel(const Vec3& vel_enu, const Vec3& lever_arm, bool is_float,
                           double vel_std_xy, double extra_noise_scale,
                           bool allow_adapt, bool yaw_locked) {
    if (!vel_enu.AllFinite()) return false;

    const Vec3 v_ant_pred = v_ + R_ * last_gyro_unbiased_.Cross(lever_arm);
    const Vec3 innov_v = vel_enu - v_ant_pred;

    Mat3x15 H;
    if (yaw_locked) {
        H.SetBlock(0, 0, SO3::Hat(v_ant_pred) * -1.0);
    }
    H.SetBlock(0, 3, Mat3::Identity());
    if (lever_arm.SquaredNorm() > 1e-8) {
        H.SetBlock(0, 9, R_.Matrix() * SO3::Hat(lever_arm));
    }

    const bool use_custom_std = (vel_std_xy > 0.0 && std::isfinite(vel_std_xy));
    const double eff_std = use_custom_std ? vel_std_xy : std::sqrt(r_gnss_vel_);
    const double ns = std::max(1.0, extra_noise_scale) * (is_float ? 3.0 : 1.0);
    const double sxy = eff_std * ns;
    const double sz = std::max(0.50, 3.0 * eff_std) * ns;
    Mat3 R_mat;
    R_mat(0, 0) = sxy * sxy;
    R_mat(1, 1) = sxy * sxy;
    R_mat(2, 2) = sz * sz;

    Mat<3, 1> innov;
    innov(0, 0) = innov_v.x;
    innov(1, 0) = innov_v.y;
    innov(2, 0) = innov_v.z;

    const Mat15x3 PHt = cov_ * H.Transpose();
    const Mat3 S = H * PHt + R_mat;
    Mat3 S_inv;
    if (!S.AllFinite() || !Invert3(S, S_inv, 1e-18)) return false;

    const double d2 = (innov.Transpose() * (S_inv * innov))(0, 0);
    if (!std::isfinite(d2) || d2 > 64.0) return false;

    bool huber_scaled = false;
    if (d2 > 16.0) {
        R_mat *= std::min(10.0, std::sqrt(d2 / 16.0));
        huber_scaled = true;
    }

    Mat<3, 1> post_cov_diag;
    if (!ApplyUpdate<3>(H, innov, R_mat, &post_cov_diag)) return false;

    if (options_.enable_adaptive_noise && allow_adapt && !huber_scaled && !is_float &&
        !use_custom_std && extra_noise_scale <= 1.05 && vel_enu.Head2().Norm() > 0.15) {
        const Vec3 post_v_ant = v_ + R_ * last_gyro_unbiased_.Cross(lever_arm);
        const Vec3 pr = vel_enu - post_v_ant;
        const double resid_xy = std::sqrt(0.5 * (pr.x * pr.x + pr.y * pr.y));
        const double pcov_xy = 0.5 * (post_cov_diag(0, 0) + post_cov_diag(1, 0));
        UpdateAdaptiveVar(r_gnss_vel_, resid_xy, pcov_xy, options_.adaptive_alpha_gnss,
                          options_.gnss_vel_std_min, options_.gnss_vel_std_max);
    }
    return true;
}

bool RIEKF::ObserveHeading(double heading_rad, double heading_noise,
                           double max_innov_rad, bool adapt_mag_noise) {
    if (!std::isfinite(heading_rad) || !std::isfinite(heading_noise) || heading_noise <= 1e-6) {
        return false;
    }

    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    R_.ToRPY(roll, pitch, yaw);
    const double yaw_diff = WrapToPi(heading_rad - yaw);
    if (std::fabs(yaw_diff) > max_innov_rad) return false;

    const Mat3 Rm = R_.Matrix();
    const double denom = Rm(0, 0) * Rm(0, 0) + Rm(1, 0) * Rm(1, 0);
    if (denom < 1e-6) return false;

    Mat1x15 H;
    H(0, 0) = -(Rm(0, 0) * Rm(2, 0)) / denom;
    H(0, 1) = -(Rm(1, 0) * Rm(2, 0)) / denom;
    H(0, 2) = 1.0;

    Mat<1, 1> innov;
    innov(0, 0) = yaw_diff;
    Mat<1, 1> R_mat;
    R_mat(0, 0) = heading_noise * heading_noise;
    Mat<1, 1> post_cov_diag;

    if (!ApplyUpdate<1>(H, innov, R_mat, &post_cov_diag)) return false;

    if (options_.enable_adaptive_noise && adapt_mag_noise) {
        double pr = 0.0, pp = 0.0, py = 0.0;
        R_.ToRPY(pr, pp, py);
        UpdateAdaptiveVar(r_mag_, WrapToPi(heading_rad - py), post_cov_diag(0, 0),
                          options_.adaptive_alpha_mag, options_.mag_std_min, options_.mag_std_max);
    }
    return true;
}

bool RIEKF::ObserveMag(const Vec3& raw_mag, const Vec3& hard_iron_bias,
                       double yaw_offset, double noise_override) {
    const Vec3 m_corr = raw_mag - hard_iron_bias;
    if (!m_corr.AllFinite() || m_corr.Norm() < 1e-3) return false;

    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    R_.ToRPY(roll, pitch, yaw);
    const Vec3 m_level = (SO3::RotY(pitch) * SO3::RotX(roll)) * m_corr;
    if (std::hypot(m_level.x, m_level.y) < 1e-4) return false;

    const double heading_meas = WrapToPi(std::atan2(m_level.x, m_level.y) + yaw_offset);
    const double use_noise = (noise_override > 0.0) ? noise_override : std::sqrt(r_mag_);
    return ObserveHeading(heading_meas, use_noise, options_.mag_max_innov_rad, noise_override <= 0.0);
}

void RIEKF::SnapYaw(double new_yaw_rad, double new_yaw_std) {
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    R_.ToRPY(roll, pitch, yaw);
    const SO3 dRz = SO3::RotZ(WrapToPi(new_yaw_rad - yaw));
    R_ = dRz * R_;
    v_ = dRz * v_;
    for (int i = 0; i < 15; ++i) {
        cov_(2, i) = 0.0;
        cov_(i, 2) = 0.0;
    }
    cov_(2, 2) = new_yaw_std * new_yaw_std;
}

void RIEKF::ResetPosVel(const Vec3& new_p, const Vec3& new_v) {
    if (!new_p.AllFinite() || !new_v.AllFinite()) return;
    p_ = new_p;
    v_ = new_v;
    cov_.SetBlock(3, 3, Mat3::Identity() * 0.02);
    cov_.SetBlock(6, 6, Mat3::Identity() * 0.04);
    cov_.SetBlock(3, 0, Mat3::Zero());
    cov_.SetBlock(0, 3, Mat3::Zero());
    cov_.SetBlock(6, 0, Mat3::Zero());
    cov_.SetBlock(0, 6, Mat3::Zero());
    SanitizeCovariance();
}

void RIEKF::CorrectPosXY(const Vec2& new_xy) {
    if (!new_xy.AllFinite()) return;
    p_.x = new_xy.x;
    p_.y = new_xy.y;
    cov_(6, 6) = std::max(cov_(6, 6), 0.04);
    cov_(7, 7) = std::max(cov_(7, 7), 0.04);
    SanitizeCovariance();
}

}  // namespace pose_fusion
