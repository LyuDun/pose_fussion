#include "riekf.hpp"

#include <cmath>

namespace pose_fusion {

void RIEKF::ResetAdaptiveNoises(const RIEKF_Options& options) {
    r_gnss_fix_ = Vec3d(options.gnss_pos_noise_ * options.gnss_pos_noise_,
                        options.gnss_pos_noise_ * options.gnss_pos_noise_,
                        options.gnss_height_noise_ * options.gnss_height_noise_);
    r_gnss_flt_ = Vec3d(options.gnss_float_pos_noise_ * options.gnss_float_pos_noise_,
                        options.gnss_float_pos_noise_ * options.gnss_float_pos_noise_,
                        options.gnss_float_height_noise_ * options.gnss_float_height_noise_);
    r_odom_vx_ = options.odom_var_ * options.odom_var_;
    r_mag_ = options.mag_noise_ * options.mag_noise_;
    est_imu_dt_ = options.imu_dt_;
    imu_dt_inited_ = false;
}

void RIEKF::UpdateAdaptiveVar(double& var, double post_resid, double post_cov_diag,
                              double alpha, double min_std, double max_std) {
    if (!std::isfinite(post_resid) || !std::isfinite(post_cov_diag)) {
        return;
    }
    const double sample = post_resid * post_resid + std::max(0.0, post_cov_diag);
    const double updated = alpha * var + (1.0 - alpha) * sample;
    var = math::Clamp(updated, min_std * min_std, max_std * max_std);
}

template <int M>
bool RIEKF::ApplyUpdate(
    const Eigen::Matrix<double, M, 15, (M == 1 ? Eigen::RowMajor : Eigen::ColMajor) | Eigen::DontAlign>& H,
    const Eigen::Matrix<double, M, 1, Eigen::DontAlign>& innov,
    const Eigen::Matrix<double, M, M, Eigen::DontAlign>& R_mat,
    Eigen::Matrix<double, M, 1, Eigen::DontAlign>* post_cov_diag_out) {
    using MatMM = Eigen::Matrix<double, M, M, Eigen::DontAlign>;
    using Mat15M = Eigen::Matrix<double, 15, M, Eigen::DontAlign>;

    const Mat15M PHt = cov_ * H.transpose();
    const MatMM S = H * PHt + R_mat;
    if (!S.allFinite()) {
        return false;
    }

    const double det = S.determinant();
    if (!std::isfinite(det) || std::fabs(det) < 1e-18) {
        return false;
    }

    const Mat15M K = PHt * S.inverse();
    const Vec15d dx = K * innov;
    if (!K.allFinite() || !dx.allFinite()) {
        return false;
    }

    // Joseph 形式协方差更新，保证数值对称与半正定
    const Mat15d I_KH = Mat15d::Identity() - K * H;
    Mat15d new_cov = I_KH * cov_ * I_KH.transpose() + K * R_mat * K.transpose();
    new_cov = 0.5 * (new_cov + new_cov.transpose());
    if (!new_cov.allFinite()) {
        return false;
    }

    // 精确 SE_2(3) 指数映射回缩
    const Vec3d dphi = dx.template segment<3>(0);
    const SO3 dR = SO3::exp(dphi);
    const Mat3d Jl = math::LeftJacobianSO3(dphi);

    const SO3 new_R = dR * R_;
    const Vec3d new_v = dR * v_ + Jl * dx.template segment<3>(3);
    const Vec3d new_p = dR * p_ + Jl * dx.template segment<3>(6);
    if (!new_v.allFinite() || !new_p.allFinite()) {
        return false;
    }

    R_ = new_R;
    v_ = new_v;
    p_ = new_p;

    if (options_.update_bias_gyro_) {
        bg_ += dx.template segment<3>(9);
    }
    if (options_.update_bias_acce_) {
        ba_ += dx.template segment<3>(12);
    }

    for (int i = 0; i < 3; ++i) {
        bg_(i) = math::Clamp(bg_(i), -0.5, 0.5);
        ba_(i) = math::Clamp(ba_(i), -2.0, 2.0);
    }

    cov_ = new_cov;

    if (post_cov_diag_out) {
        const MatMM HPpostHt = H * (cov_ * H.transpose());
        *post_cov_diag_out = HPpostHt.diagonal();
    }
    return true;
}

void RIEKF::SetInitialConditions(const RIEKF_Options& options, const Vec3d& init_bg, const Vec3d& init_ba,
                                 const Vec3d& gravity, const SO3& init_R, bool has_initial_yaw) {
    options_ = options;
    ResetAdaptiveNoises(options_);

    bg_ = init_bg;
    ba_ = init_ba;
    g_ = gravity;
    R_ = init_R;
    v_.setZero();
    p_.setZero();
    last_gyro_unbiased_.setZero();

    cov_.setZero();
    const double rp_var = std::pow(3.0 * math::kDEG2RAD, 2);
    const double yaw_var = has_initial_yaw ? std::pow(20.0 * math::kDEG2RAD, 2)
                                           : std::pow(90.0 * math::kDEG2RAD, 2);
    cov_(0, 0) = rp_var;
    cov_(1, 1) = rp_var;
    cov_(2, 2) = yaw_var;
    cov_.template block<3, 3>(3, 3) = Mat3d::Identity() * 0.01;
    cov_.template block<3, 3>(6, 6) = Mat3d::Identity() * 0.01;
    cov_.template block<3, 3>(9, 9) = Mat3d::Identity() * (options_.init_bg_std_ * options_.init_bg_std_);
    cov_.template block<3, 3>(12, 12) = Mat3d::Identity() * (0.05 * 0.05);

    first_gnss_ = true;
    time_inited_ = false;
    gnss_reject_streak_ = 0;
    has_gnss_accept_time_ = false;
}

bool RIEKF::Predict(const IMU& imu) {
    if (!time_inited_) {
        current_time_ = imu.timestamp_;
        time_inited_ = true;
        return false;
    }

    const double dt = imu.timestamp_ - current_time_;
    if (dt <= 1e-6) {
        return false;
    }

    if (dt < 0.25) {
        if (!imu_dt_inited_) {
            est_imu_dt_ = dt;
            imu_dt_inited_ = true;
        } else {
            est_imu_dt_ = 0.98 * est_imu_dt_ + 0.02 * dt;
        }
        options_.max_imu_dt_ = math::Clamp(10.0 * est_imu_dt_, 0.25, 1.0);
    }

    if (dt > options_.max_imu_dt_) {
        current_time_ = imu.timestamp_;
        cov_.template block<3, 3>(0, 0) += Mat3d::Identity() * 0.01;
        cov_.template block<3, 3>(3, 3) += Mat3d::Identity() * 0.05;
        cov_.template block<3, 3>(6, 6) += Mat3d::Identity() * 0.10;
        return false;
    }

    const Vec3d omega = imu.gyro_ - bg_;
    const Vec3d acce_b = imu.acce_ - ba_;
    last_gyro_unbiased_ = omega;

    const SO3 R_old = R_;
    const Vec3d v_old = v_;
    const Vec3d p_old = p_;

    // 中值积分更新名义状态
    const SO3 new_R = R_old * SO3::exp(omega * dt);
    const Vec3d a_w = 0.5 * (R_old * acce_b + new_R * acce_b) + g_;
    const Vec3d new_v = v_old + a_w * dt;
    const Vec3d new_p = p_old + v_old * dt + 0.5 * a_w * dt * dt;

    if (!new_v.allFinite() || !new_p.allFinite()) {
        current_time_ = imu.timestamp_;
        return false;
    }

    // SE_2(3) x R^6 连续时间误差矩阵 A
    const Mat3d Rm = R_old.matrix();
    const Mat3d V_hat = SO3::hat(v_old);
    const Mat3d P_hat = SO3::hat(p_old);

    Mat15d A = Mat15d::Zero();
    A.template block<3, 3>(0, 9) = -Rm;
    A.template block<3, 3>(3, 0) = SO3::hat(g_);
    A.template block<3, 3>(3, 9) = -V_hat * Rm;
    A.template block<3, 3>(3, 12) = -Rm;
    A.template block<3, 3>(6, 3) = Mat3d::Identity();
    A.template block<3, 3>(6, 9) = -P_hat * Rm;

    // 2 阶泰勒展开离散状态转移矩阵
    const Mat15d Phi = Mat15d::Identity() + A * dt + 0.5 * (A * A) * (dt * dt);

    // 解析化构造 G * Qc * G^T（R * R^T = I，避免额外矩阵乘法和动态内存）
    const double sg2 = options_.gyro_var_ * options_.gyro_var_;
    const double sa2 = options_.acce_var_ * options_.acce_var_;
    const double sbg2 = options_.bias_gyro_var_ * options_.bias_gyro_var_;
    const double sba2 = options_.bias_acce_var_ * options_.bias_acce_var_;

    Mat15d Qc = Mat15d::Zero();
    Qc.template block<3, 3>(0, 0) = sg2 * Mat3d::Identity();
    Qc.template block<3, 3>(0, 3) = -sg2 * V_hat;
    Qc.template block<3, 3>(0, 6) = -sg2 * P_hat;
    Qc.template block<3, 3>(3, 0) = sg2 * V_hat;
    Qc.template block<3, 3>(3, 3) = sg2 * (V_hat * V_hat.transpose()) + sa2 * Mat3d::Identity();
    Qc.template block<3, 3>(3, 6) = sg2 * (V_hat * P_hat.transpose());
    Qc.template block<3, 3>(6, 0) = sg2 * P_hat;
    Qc.template block<3, 3>(6, 3) = sg2 * (P_hat * V_hat.transpose());
    Qc.template block<3, 3>(6, 6) = sg2 * (P_hat * P_hat.transpose()) + 1e-6 * Mat3d::Identity();
    Qc.template block<3, 3>(9, 9) = sbg2 * Mat3d::Identity();
    Qc.template block<3, 3>(12, 12) = sba2 * Mat3d::Identity();

    const Mat15d Qd = Phi * (Qc * dt) * Phi.transpose();
    Mat15d new_cov = Phi * cov_ * Phi.transpose() + Qd;
    new_cov = 0.5 * (new_cov + new_cov.transpose());
    if (!new_cov.allFinite()) {
        current_time_ = imu.timestamp_;
        return false;
    }

    R_ = new_R;
    v_ = new_v;
    p_ = new_p;
    cov_ = new_cov;
    current_time_ = imu.timestamp_;

    if (options_.enable_gravity_update_) {
        ObserveGravity(imu.acce_, omega);
    }

    return true;
}

bool RIEKF::ObserveGravity(const Vec3d& raw_acce, const Vec3d& omega) {
    const double g_norm = g_.norm();
    if (g_norm < 1.0) {
        return false;
    }

    // 扣除向心加速度分量 omega x v_body
    const Vec3d v_b = R_.inverse() * v_;
    const Vec3d accel = raw_acce - ba_ - omega.cross(v_b);
    const double a_norm = accel.norm();
    const double a_err = std::fabs(a_norm - g_norm);

    if (a_norm < 1.0 || a_err > options_.gravity_max_acc_err_ || omega.norm() > options_.gravity_max_gyro_) {
        return false;
    }

    const Vec3d u_meas = accel / a_norm;
    const Vec3d u_w = -g_ / g_norm;  // (0, 0, 1)
    const Vec3d innov = R_ * u_meas - u_w;

    // 左扰动右不变雅可比：恒定且与 yaw 完全解耦
    Mat3_15d H = Mat3_15d::Zero();
    H.template block<3, 3>(0, 0) = SO3::hat(u_w);

    const double sigma = options_.gravity_obs_noise_ * (1.0 + 3.0 * a_err);
    const Mat3d R_mat = (sigma * sigma) * Mat3d::Identity();

    return ApplyUpdate<3>(H, innov, R_mat, nullptr);
}

bool RIEKF::ObserveWheelSpeed(const Odom& odom, double odom_scale,
                              double extra_noise_scale, bool allow_adapt) {
    // 车体坐标系 3D 非完整性约束：仅使用 vx_，绝不将 vw_ 当作垂向线速度
    const Vec3d z_vb(odom_scale * odom.vx_, 0.0, 0.0);
    const Vec3d v_b = R_.inverse() * v_;
    const Vec3d innov = z_vb - v_b;

    // 右不变特性：对姿态误差 dphi 雅可比恒为零！
    Mat3_15d H = Mat3_15d::Zero();
    H.template block<3, 3>(0, 3) = R_.matrix().transpose();

    const double ns = std::max(1.0, extra_noise_scale);
    const double ns2 = ns * ns;
    Mat3d R_mat = Mat3d::Zero();
    R_mat(0, 0) = r_odom_vx_ * ns2;
    R_mat(1, 1) = options_.odom_lat_noise_ * options_.odom_lat_noise_ * ns2;
    R_mat(2, 2) = options_.odom_vert_noise_ * options_.odom_vert_noise_;

    const Mat3d S = H * cov_ * H.transpose() + R_mat;
    const double det = S.determinant();
    if (!S.allFinite() || !std::isfinite(det) || std::fabs(det) < 1e-18) {
        return false;
    }

    const double d2 = (innov.transpose() * S.inverse() * innov)(0, 0);
    if (!std::isfinite(d2) || d2 > 4.0 * options_.odom_chi2_thresh_) {
        return false;
    }

    bool huber_scaled = false;
    if (d2 > options_.odom_chi2_thresh_) {
        R_mat *= (d2 / options_.odom_chi2_thresh_);
        huber_scaled = true;
    }

    Vec3d post_cov_diag = Vec3d::Zero();
    if (!ApplyUpdate<3>(H, innov, R_mat, &post_cov_diag)) {
        return false;
    }

    // 仅在正常、运动、非打滑且非 Huber 膨胀帧上做 RA-EKF 自适应
    if (options_.enable_adaptive_noise_ && allow_adapt && !huber_scaled && ns <= 1.05 &&
        std::fabs(odom.vx_) > 0.05) {
        const Vec3d post_vb = R_.inverse() * v_;
        const double post_resid_vx = z_vb.x() - post_vb.x();
        UpdateAdaptiveVar(r_odom_vx_, post_resid_vx, post_cov_diag.x(),
                          options_.adaptive_alpha_odom_,
                          options_.odom_vx_std_min_, options_.odom_vx_std_max_);
    }
    return true;
}

bool RIEKF::ObserveNonHolonomic(double lat_noise, double vert_noise) {
    const Vec3d v_b = R_.inverse() * v_;
    const Vec2d innov(-v_b.y(), -v_b.z());

    Mat2_15d H = Mat2_15d::Zero();
    const Mat3d Rt = R_.matrix().transpose();
    H.template block<2, 3>(0, 3) = Rt.template block<2, 3>(1, 0);

    Mat2d R_mat = Mat2d::Zero();
    R_mat(0, 0) = lat_noise * lat_noise;
    R_mat(1, 1) = vert_noise * vert_noise;

    return ApplyUpdate<2>(H, innov, R_mat, nullptr);
}

bool RIEKF::ObserveZeroVelocity() {
    const Vec3d innov = -(R_.inverse() * v_);

    Mat3_15d H = Mat3_15d::Zero();
    H.template block<3, 3>(0, 3) = R_.matrix().transpose();

    const double r = options_.zupt_vel_noise_ * options_.zupt_vel_noise_;
    const Mat3d R_mat = r * Mat3d::Identity();

    return ApplyUpdate<3>(H, innov, R_mat, nullptr);
}

bool RIEKF::ObserveZeroAngularRate(const Vec3d& raw_gyro) {
    const Vec3d innov = raw_gyro - bg_;
    if (innov.norm() > 0.05) {
        return false;
    }

    Mat3_15d H = Mat3_15d::Zero();
    H.template block<3, 3>(0, 9) = Mat3d::Identity();

    const double r = options_.zaru_gyro_noise_ * options_.zaru_gyro_noise_;
    const Mat3d R_mat = r * Mat3d::Identity();

    return ApplyUpdate<3>(H, innov, R_mat, nullptr);
}

bool RIEKF::ObserveGps(const GNSS& gnss, const Vec3d& lever_arm, bool is_float, double max_expected_speed,
                       double extra_noise_scale, bool allow_adapt,
                       double max_pos_step, bool yaw_locked) {
    const Vec3d z_ant = gnss.utm_pose_.translation();
    if (!z_ant.allFinite()) {
        return false;
    }

    if (first_gnss_) {
        if (is_float) {
            return false;
        }
        p_ = z_ant - R_ * lever_arm;
        first_gnss_ = false;
        gnss_reject_streak_ = 0;
        last_gnss_accept_time_ = gnss.unix_time_;
        has_gnss_accept_time_ = true;
        return true;
    }

    const Vec3d p_ant_pred = p_ + R_ * lever_arm;
    const Vec3d innov = z_ant - p_ant_pred;

    // 右不变位置观测雅可比；航向尚未锁定时屏蔽姿态块，避免未对齐杆臂污染 roll/pitch/yaw
    Mat3_15d H = Mat3_15d::Zero();
    if (yaw_locked) {
        H.template block<3, 3>(0, 0) = -SO3::hat(p_ant_pred);
    }
    H.template block<3, 3>(0, 6) = Mat3d::Identity();

    const double ns = std::max(1.0, extra_noise_scale);
    const double ns2 = ns * ns;
    const Vec3d r_vec = is_float ? r_gnss_flt_ : r_gnss_fix_;
    Mat3d R_mat = Mat3d::Zero();
    R_mat(0, 0) = r_vec.x() * ns2;
    R_mat(1, 1) = r_vec.y() * ns2;
    R_mat(2, 2) = r_vec.z() * ns2;

    const double dt_g = has_gnss_accept_time_ ? (gnss.unix_time_ - last_gnss_accept_time_) : 1.0;
    const double eff_spd = std::max(0.8, std::min(options_.max_robot_speed_, max_expected_speed));
    const double max_jump = (dt_g > 0.0 && dt_g < 10.0) ? std::max(2.5, 2.5 * eff_spd * dt_g)
                                                       : std::max(10.0, 2.5 * eff_spd * 10.0);

    const Mat3d S = H * cov_ * H.transpose() + R_mat;
    const double det = S.determinant();
    if (!S.allFinite() || !std::isfinite(det) || std::fabs(det) < 1e-18) {
        return false;
    }

    const double d2 = (innov.transpose() * S.inverse() * innov)(0, 0);
    const double chi2_th = is_float ? options_.gnss_float_chi2_thresh_ : options_.gnss_chi2_thresh_;
    const bool jump_outlier = (innov.head<2>().norm() > max_jump);

    if (!std::isfinite(d2) || jump_outlier) {
        if (is_float) {
            return false;
        }
        if (gnss_reject_streak_ > 0 && (z_ant - last_rejected_gnss_).head<2>().norm() < 2.0) {
            ++gnss_reject_streak_;
        } else {
            gnss_reject_streak_ = 1;
        }
        last_rejected_gnss_ = z_ant;

        // 连续 5 帧一致的固定解才允许重锁定，杜绝 1~2 帧跳变野值拉飞轨迹
        if (gnss_reject_streak_ >= 5) {
            p_ = z_ant - R_ * lever_arm;
            cov_.template block<3, 3>(6, 6) = Mat3d::Identity() * 0.25;
            gnss_reject_streak_ = 0;
            last_gnss_accept_time_ = gnss.unix_time_;
            has_gnss_accept_time_ = true;
            return true;
        }
        return false;
    }

    bool huber_scaled = false;
    if (d2 > chi2_th) {
        if (is_float) {
            return false;
        }
        R_mat *= (d2 / chi2_th);
        huber_scaled = true;
    }

    // 失锁恢复期平滑步长限幅：若单帧更新导致实际全局位置跳变超过 max_pos_step，则逐步膨胀 R
    if (max_pos_step > 0.0 && !is_float) {
        const Eigen::Matrix<double, 15, 3, Eigen::DontAlign> PHt = cov_ * H.transpose();
        for (int iter = 0; iter < 12; ++iter) {
            const Mat3d S_chk = H * PHt + R_mat;
            const double det_chk = S_chk.determinant();
            if (!S_chk.allFinite() || !std::isfinite(det_chk) || std::fabs(det_chk) < 1e-18) {
                break;
            }
            const Vec15d dx_chk = (PHt * S_chk.inverse()) * innov;
            if (!dx_chk.allFinite()) {
                break;
            }
            const Vec3d dphi_chk = dx_chk.template segment<3>(0);
            const Vec3d new_p_chk = SO3::exp(dphi_chk) * p_ + math::LeftJacobianSO3(dphi_chk) * dx_chk.template segment<3>(6);
            const double step_xy = (new_p_chk - p_).head<2>().norm();
            if (!std::isfinite(step_xy) || step_xy <= max_pos_step) {
                break;
            }
            const double ratio = step_xy / max_pos_step;
            const double mult = math::Clamp(ratio * ratio * 1.15, 1.5, 100.0);
            R_mat *= mult;
            huber_scaled = true;
            if (R_mat(0, 0) > 1e6) {
                break;
            }
        }
    }

    Vec3d post_cov_diag = Vec3d::Zero();
    if (!ApplyUpdate<3>(H, innov, R_mat, &post_cov_diag)) {
        return false;
    }

    gnss_reject_streak_ = 0;
    last_gnss_accept_time_ = gnss.unix_time_;
    has_gnss_accept_time_ = true;

    // 残差驱动自适应测量噪声 (RA-EKF)
    if (options_.enable_adaptive_noise_ && allow_adapt && !huber_scaled && ns <= 1.05) {
        const Vec3d post_ant = p_ + R_ * lever_arm;
        const Vec3d post_resid = z_ant - post_ant;
        Vec3d& target = is_float ? r_gnss_flt_ : r_gnss_fix_;
        const double xy_min = is_float ? options_.gnss_flt_xy_std_min_ : options_.gnss_fix_xy_std_min_;
        const double xy_max = is_float ? options_.gnss_flt_xy_std_max_ : options_.gnss_fix_xy_std_max_;
        const double z_min = is_float ? options_.gnss_flt_z_std_min_ : options_.gnss_fix_z_std_min_;
        const double z_max = is_float ? options_.gnss_flt_z_std_max_ : options_.gnss_fix_z_std_max_;
        UpdateAdaptiveVar(target.x(), post_resid.x(), post_cov_diag.x(),
                          options_.adaptive_alpha_gnss_, xy_min, xy_max);
        UpdateAdaptiveVar(target.y(), post_resid.y(), post_cov_diag.y(),
                          options_.adaptive_alpha_gnss_, xy_min, xy_max);
        UpdateAdaptiveVar(target.z(), post_resid.z(), post_cov_diag.z(),
                          options_.adaptive_alpha_gnss_, z_min, z_max);
    }
    return true;
}

bool RIEKF::ObserveHeading(double heading_rad, double heading_noise, double max_innov_rad,
                           bool adapt_mag_noise) {
    if (!std::isfinite(heading_rad) || !std::isfinite(heading_noise) || heading_noise <= 1e-6) {
        return false;
    }

    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    math::RotationToRPY(R_.matrix(), roll, pitch, yaw);

    const double yaw_diff = math::WrapToPi(heading_rad - yaw);
    if (std::fabs(yaw_diff) > max_innov_rad) {
        return false;
    }

    const Mat3d Rm = R_.matrix();
    const double denom = Rm(0, 0) * Rm(0, 0) + Rm(1, 0) * Rm(1, 0);
    if (denom < 1e-6) {
        return false;
    }

    // 精确的左扰动偏航角雅可比
    Mat1_15d H = Mat1_15d::Zero();
    H(0, 0) = -(Rm(0, 0) * Rm(2, 0)) / denom;
    H(0, 1) = -(Rm(1, 0) * Rm(2, 0)) / denom;
    H(0, 2) = 1.0;

    Eigen::Matrix<double, 1, 1, Eigen::DontAlign> innov;
    innov(0, 0) = yaw_diff;
    Eigen::Matrix<double, 1, 1, Eigen::DontAlign> R_mat;
    R_mat(0, 0) = heading_noise * heading_noise;
    Eigen::Matrix<double, 1, 1, Eigen::DontAlign> post_cov_diag;
    post_cov_diag.setZero();

    if (!ApplyUpdate<1>(H, innov, R_mat, &post_cov_diag)) {
        return false;
    }

    if (options_.enable_adaptive_noise_ && adapt_mag_noise) {
        double pr = 0.0, pp = 0.0, py = 0.0;
        math::RotationToRPY(R_.matrix(), pr, pp, py);
        const double post_resid = math::WrapToPi(heading_rad - py);
        UpdateAdaptiveVar(r_mag_, post_resid, post_cov_diag(0, 0),
                          options_.adaptive_alpha_mag_,
                          options_.mag_std_min_, options_.mag_std_max_);
    }
    return true;
}

bool RIEKF::ObserveMag(const Mag& magnet, const Vec3d& hard_iron_bias, double yaw_offset,
                       double noise_override) {
    const Vec3d m_corr = magnet.mag_ - hard_iron_bias;
    if (!m_corr.allFinite() || m_corr.norm() < 1e-3) {
        return false;
    }

    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    math::RotationToRPY(R_.matrix(), roll, pitch, yaw);

    const Vec3d m_level = (SO3::rotY(pitch) * SO3::rotX(roll)) * m_corr;
    if (std::hypot(m_level.x(), m_level.y()) < 1e-4) {
        return false;
    }

    const double heading_meas = math::WrapToPi(std::atan2(m_level.x(), m_level.y()) + yaw_offset);
    const double use_noise = (noise_override > 0.0) ? noise_override : std::sqrt(r_mag_);
    const bool adapt = (noise_override <= 0.0);
    return ObserveHeading(heading_meas, use_noise, options_.mag_max_innov_rad_, adapt);
}

void RIEKF::SnapYaw(double new_yaw_rad, double new_yaw_std) {
    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    math::RotationToRPY(R_.matrix(), roll, pitch, yaw);
    const double yaw_diff = math::WrapToPi(new_yaw_rad - yaw);
    const SO3 dRz = SO3::rotZ(yaw_diff);

    // 原地旋转姿态与速度，不移动全局位置 p_（避免大坐标场景如 4.txt 被绕原点甩飞）
    R_ = dRz * R_;
    v_ = dRz * v_;

    cov_.row(2).setZero();
    cov_.col(2).setZero();
    cov_(2, 2) = new_yaw_std * new_yaw_std;
}

void RIEKF::ResetPosVel(const Vec3d& new_p, const Vec3d& new_v) {
    if (!new_p.allFinite() || !new_v.allFinite()) {
        return;
    }
    p_ = new_p;
    v_ = new_v;
    cov_.template block<3, 3>(3, 3) = Mat3d::Identity() * 0.02;
    cov_.template block<3, 3>(6, 6) = Mat3d::Identity() * 0.04;
    cov_.template block<3, 3>(3, 0).setZero();
    cov_.template block<3, 3>(0, 3).setZero();
    cov_.template block<3, 3>(6, 0).setZero();
    cov_.template block<3, 3>(0, 6).setZero();
}

}  // namespace pose_fusion
