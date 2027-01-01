#include "eskf.hpp"

#include <cmath>

namespace pose_fusion {

template <int M>
bool ESKF::ApplyMeasurementUpdate(
    const Eigen::Matrix<double, M, 18, (M == 1 ? Eigen::RowMajor : Eigen::ColMajor) | Eigen::DontAlign>& H,
    const Eigen::Matrix<double, M, 1, Eigen::DontAlign>& innov,
    const Eigen::Matrix<double, M, M, Eigen::DontAlign>& R_mat) {
    using MatMM = Eigen::Matrix<double, M, M, Eigen::DontAlign>;
    using Mat18M = Eigen::Matrix<double, 18, M, Eigen::DontAlign>;

    const Mat18M PHt = cov_ * H.transpose();
    const MatMM S = H * PHt + R_mat;

    if (!S.allFinite()) {
        return false;
    }

    const double det = S.determinant();
    if (!std::isfinite(det) || std::fabs(det) < 1e-18) {
        return false;
    }

    const Mat18M K = PHt * S.inverse();
    const Vec18d dx = K * innov;
    if (!K.allFinite() || !dx.allFinite()) {
        return false;
    }

    const Mat18d I_KH = Mat18d::Identity() - K * H;
    Mat18d new_cov = I_KH * cov_ * I_KH.transpose() + K * R_mat * K.transpose();
    new_cov = 0.5 * (new_cov + new_cov.transpose());
    if (!new_cov.allFinite()) {
        return false;
    }

    dx_ = dx;
    cov_ = new_cov;
    UpdateAndReset();
    return true;
}

bool ESKF::Predict(const IMU& imu) {
    if (!time_inited_) {
        current_time_ = imu.timestamp_;
        time_inited_ = true;
        return false;
    }

    const double dt = imu.timestamp_ - current_time_;
    if (dt <= 1e-6) {
        return false;
    }
    if (dt > options_.max_imu_dt_) {
        current_time_ = imu.timestamp_;
        // 时间间隔异常，适度膨胀位置/速度/姿态协方差
        cov_.template block<3, 3>(0, 0) += Mat3d::Identity() * 0.1;
        cov_.template block<3, 3>(3, 3) += Mat3d::Identity() * 0.05;
        cov_.template block<3, 3>(6, 6) += Mat3d::Identity() * 0.01;
        return false;
    }

    const Vec3d omega = imu.gyro_ - bg_;
    const Vec3d acce_b = imu.acce_ - ba_;
    last_gyro_unbiased_ = omega;

    const SO3 R_old = R_;
    const Vec3d v_old = v_;

    // 中值积分更新名义状态
    const SO3 new_R = R_old * SO3::exp(omega * dt);
    const Vec3d a_w = 0.5 * (R_old * acce_b + new_R * acce_b) + g_;
    const Vec3d new_v = v_old + a_w * dt;
    const Vec3d new_p = p_ + v_old * dt + 0.5 * a_w * dt * dt;

    if (!new_p.allFinite() || !new_v.allFinite()) {
        current_time_ = imu.timestamp_;
        return false;
    }

    // 误差状态转移矩阵 F
    Mat18d F = Mat18d::Identity();
    F.template block<3, 3>(0, 3) = Mat3d::Identity() * dt;
    F.template block<3, 3>(3, 6) = -R_old.matrix() * SO3::hat(acce_b) * dt;
    F.template block<3, 3>(3, 12) = -R_old.matrix() * dt;
    if (!options_.fix_gravity_) {
        F.template block<3, 3>(3, 15) = Mat3d::Identity() * dt;
    }
    F.template block<3, 3>(6, 6) = SO3::exp(-omega * dt).matrix();
    F.template block<3, 3>(6, 9) = -Mat3d::Identity() * dt;

    // 连续时间过程噪声按 dt 离散化
    const double qv = options_.acce_var_ * options_.acce_var_ * dt;
    const double qp = 0.25 * qv * dt * dt;
    const double qt = options_.gyro_var_ * options_.gyro_var_ * dt;
    const double qbg = options_.bias_gyro_var_ * options_.bias_gyro_var_ * dt;
    const double qba = options_.bias_acce_var_ * options_.bias_acce_var_ * dt;

    MotionNoiseT Q_dt = MotionNoiseT::Zero();
    Q_dt.diagonal() << qp, qp, qp,
                       qv, qv, qv,
                       qt, qt, qt,
                       qbg, qbg, qbg,
                       qba, qba, qba,
                       0.0, 0.0, 0.0;

    Mat18d new_cov = F * cov_ * F.transpose() + Q_dt;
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

bool ESKF::ObserveGravity(const Vec3d& raw_acce, const Vec3d& omega) {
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
    const Vec3d u_pred = R_.inverse() * (-g_ / g_norm);

    Mat3_18d H = Mat3_18d::Zero();
    H.template block<3, 3>(0, 6) = SO3::hat(u_pred);

    const double sigma = options_.gravity_obs_noise_ * (1.0 + 3.0 * a_err);
    const Mat3d R_mat = (sigma * sigma) * Mat3d::Identity();
    const Vec3d innov = u_meas - u_pred;

    return ApplyMeasurementUpdate<3>(H, innov, R_mat);
}

bool ESKF::ObserveWheelSpeed(const Odom& odom, double odom_scale) {
    // 车体坐标系 3D 非完整性约束：vx 为缩放后的轮速，vy=0, vz=0
    // 绝不将角速度 vw (odom.velocity_.z()) 当作垂向线速度！
    const Vec3d z_vb(odom_scale * odom.velocity_.x(), 0.0, 0.0);
    const Vec3d v_b = R_.inverse() * v_;
    const Vec3d innov = z_vb - v_b;

    Mat3_18d H = Mat3_18d::Zero();
    H.template block<3, 3>(0, 3) = R_.matrix().transpose();
    H.template block<3, 3>(0, 6) = SO3::hat(v_b);

    Mat3d R_mat = Mat3d::Zero();
    R_mat(0, 0) = options_.odom_var_ * options_.odom_var_;
    R_mat(1, 1) = options_.odom_lat_noise_ * options_.odom_lat_noise_;
    R_mat(2, 2) = options_.odom_vert_noise_ * options_.odom_vert_noise_;

    const Mat3d S = H * cov_ * H.transpose() + R_mat;
    const double det = S.determinant();
    if (!S.allFinite() || !std::isfinite(det) || std::fabs(det) < 1e-18) {
        return false;
    }

    const double d2 = (innov.transpose() * S.inverse() * innov)(0, 0);
    if (!std::isfinite(d2)) {
        return false;
    }
    if (d2 > 4.0 * options_.odom_chi2_thresh_) {
        return false;
    }
    if (d2 > options_.odom_chi2_thresh_) {
        // Huber 式噪声膨胀，避免单帧打滑拉偏状态
        R_mat *= (d2 / options_.odom_chi2_thresh_);
    }

    return ApplyMeasurementUpdate<3>(H, innov, R_mat);
}

bool ESKF::ObserveNonHolonomic(double lat_noise, double vert_noise) {
    const Vec3d v_b = R_.inverse() * v_;
    const Vec2d innov(-v_b.y(), -v_b.z());

    Eigen::Matrix<double, 2, 18, Eigen::DontAlign> H;
    H.setZero();
    const Mat3d Rt = R_.matrix().transpose();
    const Mat3d hv = SO3::hat(v_b);
    H.template block<2, 3>(0, 3) = Rt.template block<2, 3>(1, 0);
    H.template block<2, 3>(0, 6) = hv.template block<2, 3>(1, 0);

    Mat2d R_mat = Mat2d::Zero();
    R_mat(0, 0) = lat_noise * lat_noise;
    R_mat(1, 1) = vert_noise * vert_noise;

    return ApplyMeasurementUpdate<2>(H, innov, R_mat);
}

bool ESKF::ObserveZeroVelocity() {
    Mat3_18d H = Mat3_18d::Zero();
    H.template block<3, 3>(0, 3) = Mat3d::Identity();

    const Vec3d innov = -v_;
    const double r = options_.zupt_vel_noise_ * options_.zupt_vel_noise_;
    const Mat3d R_mat = r * Mat3d::Identity();

    return ApplyMeasurementUpdate<3>(H, innov, R_mat);
}

bool ESKF::ObserveZeroAngularRate(const Vec3d& raw_gyro) {
    const Vec3d innov = raw_gyro - bg_;
    if (innov.norm() > 0.05) {
        return false;
    }

    Mat3_18d H = Mat3_18d::Zero();
    H.template block<3, 3>(0, 9) = Mat3d::Identity();

    const double r = options_.zaru_gyro_noise_ * options_.zaru_gyro_noise_;
    const Mat3d R_mat = r * Mat3d::Identity();

    return ApplyMeasurementUpdate<3>(H, innov, R_mat);
}

bool ESKF::ObserveGps(const GNSS& gnss, const Vec3d& lever_arm, bool is_float) {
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

    Mat3_18d H = Mat3_18d::Zero();
    H.template block<3, 3>(0, 0) = Mat3d::Identity();
    H.template block<3, 3>(0, 6) = -R_.matrix() * SO3::hat(lever_arm);

    const double s_xy = is_float ? options_.gnss_float_pos_noise_ : options_.gnss_pos_noise_;
    const double s_z = is_float ? options_.gnss_float_height_noise_ : options_.gnss_height_noise_;
    Mat3d R_mat = Mat3d::Zero();
    R_mat(0, 0) = s_xy * s_xy;
    R_mat(1, 1) = s_xy * s_xy;
    R_mat(2, 2) = s_z * s_z;

    const double dt_g = has_gnss_accept_time_ ? (gnss.unix_time_ - last_gnss_accept_time_) : 1.0;
    const double max_jump = (dt_g > 0.0 && dt_g < 10.0) ? std::max(2.5, 1.5 * dt_g) : 50.0;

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
        if (gnss_reject_streak_ > 0 && (z_ant - last_rejected_gnss_).head<2>().norm() < 1.5) {
            ++gnss_reject_streak_;
        } else {
            gnss_reject_streak_ = 1;
        }
        last_rejected_gnss_ = z_ant;

        // 连续5帧彼此一致的固定解才允许重锁定，杜绝1~2帧跳变拉飞轨迹（如187m野值）
        if (gnss_reject_streak_ >= 5) {
            p_ = z_ant - R_ * lever_arm;
            cov_.template block<3, 3>(0, 0) = Mat3d::Identity() * 0.25;
            gnss_reject_streak_ = 0;
            last_gnss_accept_time_ = gnss.unix_time_;
            has_gnss_accept_time_ = true;
            return true;
        }
        return false;
    }

    if (d2 > chi2_th) {
        if (is_float) {
            return false;
        }
        // 物理距离合理但马氏距离偏大的固定解：Huber 式噪声膨胀，平滑拉回而不是卡死后硬跳
        R_mat *= (d2 / chi2_th);
    }

    gnss_reject_streak_ = 0;
    last_gnss_accept_time_ = gnss.unix_time_;
    has_gnss_accept_time_ = true;

    return ApplyMeasurementUpdate<3>(H, innov, R_mat);
}

bool ESKF::ObserveMag(const Mag& magnet, const Vec3d& hard_iron_bias, double yaw_offset) {
    const Vec3d m_corr = magnet.mag_ - hard_iron_bias;
    if (!m_corr.allFinite() || m_corr.norm() < 1e-3) {
        return false;
    }

    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    math::RotationToRPY(R_.matrix(), roll, pitch, yaw);

    // 倾角补偿：将倾斜车体系磁矢量投影回水平系（+roll, +pitch）
    const Vec3d m_level = (SO3::rotY(pitch) * SO3::rotX(roll)) * m_corr;
    if (std::hypot(m_level.x(), m_level.y()) < 1e-4) {
        return false;
    }

    // ENU 坐标系航向角定义：X=东，Y=北，atan2(m_hx, m_hy)
    const double heading_meas = math::WrapToPi(std::atan2(m_level.x(), m_level.y()) + yaw_offset);
    return ObserveHeading(heading_meas, options_.mag_noise_, options_.mag_max_innov_rad_);
}

bool ESKF::ObserveHeading(const double& heading_rad, const double& heading_noise, double max_innov_rad) {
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

    // 精确的偏航角对右扰动误差状态 δθ 的雅可比
    Mat1_18d H = Mat1_18d::Zero();
    H(0, 7) = -(Rm(0, 0) * Rm(1, 2) - Rm(1, 0) * Rm(0, 2)) / denom;
    H(0, 8) = (Rm(0, 0) * Rm(1, 1) - Rm(1, 0) * Rm(0, 1)) / denom;

    Eigen::Matrix<double, 1, 1, Eigen::DontAlign> innov;
    innov(0, 0) = yaw_diff;
    Eigen::Matrix<double, 1, 1, Eigen::DontAlign> R_mat;
    R_mat(0, 0) = heading_noise * heading_noise;

    return ApplyMeasurementUpdate<1>(H, innov, R_mat);
}

bool ESKF::ObserveSE3(const SE3& pose, double trans_noise, double ang_noise) {
    (void)ang_noise;
    Mat3_18d H = Mat3_18d::Zero();
    H.template block<3, 3>(0, 0) = Mat3d::Identity();

    const double var = trans_noise * trans_noise;
    const Mat3d R_mat = var * Mat3d::Identity();
    const Vec3d innov = pose.translation() - p_;

    return ApplyMeasurementUpdate<3>(H, innov, R_mat);
}

void ESKF::SetInitialConditions(const ESKF_Options& options, const Vec3d& init_bg, const Vec3d& init_ba,
                                const Vec3d& gravity, const SO3& init_R) {
    options_ = options;
    BuildNoise(options_);

    bg_ = init_bg;
    ba_ = init_ba;
    g_ = gravity;
    R_ = init_R;
    p_.setZero();
    v_.setZero();
    last_gyro_unbiased_.setZero();
    dx_.setZero();

    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    math::RotationToRPY(R_.matrix(), roll, pitch, yaw);
    origin_mag_yaw_ = yaw;

    // 物理合理的初始协方差
    cov_.setZero();
    cov_.template block<3, 3>(0, 0) = Mat3d::Identity() * 0.01;
    cov_.template block<3, 3>(3, 3) = Mat3d::Identity() * 0.01;
    const double rp_var = std::pow(3.0 * math::kDEG2RAD, 2);
    const double yaw_var = std::pow(15.0 * math::kDEG2RAD, 2);
    cov_(6, 6) = rp_var;
    cov_(7, 7) = rp_var;
    cov_(8, 8) = yaw_var;
    cov_.template block<3, 3>(9, 9) = Mat3d::Identity() * (0.01 * 0.01);
    cov_.template block<3, 3>(12, 12) = Mat3d::Identity() * (0.05 * 0.05);
    const double g_var = options_.fix_gravity_ ? 1e-10 : 0.01;
    cov_.template block<3, 3>(15, 15) = Mat3d::Identity() * g_var;

    first_gnss_ = true;
    time_inited_ = false;
    gnss_reject_streak_ = 0;
    has_gnss_accept_time_ = false;
}

void ESKF::SetInitialConditions(ESKF_Options options, const Vec3d& init_bg, const Vec3d& init_ba,
                                const Vec3d& gravity, const double& origin_mag_yaw) {
    SetInitialConditions(options, init_bg, init_ba, gravity, SO3::rotZ(origin_mag_yaw));
}

void ESKF::BuildNoise(const ESKF_Options& options) {
    const double ev2 = options.acce_var_ * options.acce_var_;
    const double et2 = options.gyro_var_ * options.gyro_var_;
    const double eg2 = options.bias_gyro_var_ * options.bias_gyro_var_;
    const double ea2 = options.bias_acce_var_ * options.bias_acce_var_;

    Q_.setZero();
    Q_.diagonal() << 0, 0, 0, ev2, ev2, ev2, et2, et2, et2, eg2, eg2, eg2, ea2, ea2, ea2, 0, 0, 0;

    odom_noise_.setZero();
    odom_noise_(0, 0) = options.odom_var_ * options.odom_var_;
    odom_noise_(1, 1) = options.odom_lat_noise_ * options.odom_lat_noise_;
    odom_noise_(2, 2) = options.odom_vert_noise_ * options.odom_vert_noise_;

    const double m2 = options.mag_noise_ * options.mag_noise_;
    mag_noise_.setZero();
    mag_noise_.diagonal() << m2, m2, m2;

    const double gp2 = options.gnss_pos_noise_ * options.gnss_pos_noise_;
    const double gh2 = options.gnss_height_noise_ * options.gnss_height_noise_;
    const double ga2 = options.gnss_ang_noise_ * options.gnss_ang_noise_;
    gnss_noise_.setZero();
    gnss_noise_.diagonal() << gp2, gp2, gh2, ga2, ga2, ga2;
}

void ESKF::UpdateAndReset() {
    p_ += dx_.template block<3, 1>(0, 0);
    v_ += dx_.template block<3, 1>(3, 0);
    R_ = R_ * SO3::exp(dx_.template block<3, 1>(6, 0));

    if (options_.update_bias_gyro_) {
        bg_ += dx_.template block<3, 1>(9, 0);
    }

    if (options_.update_bias_acce_) {
        ba_ += dx_.template block<3, 1>(12, 0);
    }

    if (!options_.fix_gravity_) {
        g_ += dx_.template block<3, 1>(15, 0);
    }

    // 零偏限幅，防止异常数据引起发散
    for (int i = 0; i < 3; ++i) {
        bg_(i) = math::Clamp(bg_(i), -0.5, 0.5);
        ba_(i) = math::Clamp(ba_(i), -2.0, 2.0);
    }

    ProjectCov();
    dx_.setZero();
}

void ESKF::ProjectCov() {
    Mat18d J = Mat18d::Identity();
    J.template block<3, 3>(6, 6) = Mat3d::Identity() - 0.5 * SO3::hat(dx_.template block<3, 1>(6, 0));
    cov_ = J * cov_ * J.transpose();
    cov_ = 0.5 * (cov_ + cov_.transpose());
}

}  // namespace pose_fusion
