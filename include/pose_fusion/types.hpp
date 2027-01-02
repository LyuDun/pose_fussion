#ifndef POSE_FUSION_TYPES_HPP
#define POSE_FUSION_TYPES_HPP

#include "pose_fusion/math.hpp"

namespace pose_fusion {

enum class GnssStatus : int {
    NONE = 0,
    SINGLE = 1,
    PSEUDO = 2,
    FIXED = 4,
    FLOAT = 5,
    OTHER = -1,
};

enum class FusionMode : int {
    UNINITIALIZED = 0,
    FULL_RTK = 1,
    DEAD_RECKONING = 2,
    GNSS_IMU_ONLY = 3,
    IMU_ONLY = 4,
};

struct ImuData {
    double t = 0.0;
    Vec3 gyro;
    Vec3 acce;

    ImuData() = default;
    ImuData(double t_, const Vec3& g, const Vec3& a) : t(t_), gyro(g), acce(a) {}
};

struct OdomData {
    double t = 0.0;
    double vx = 0.0;  // 车体前向线速度 (m/s)
    double vw = 0.0;  // 偏航角速度 (rad/s)

    OdomData() = default;
    OdomData(double t_, double vx_, double vw_) : t(t_), vx(vx_), vw(vw_) {}
};

struct GnssData {
    double t = 0.0;
    GnssStatus status = GnssStatus::NONE;
    double lat = 0.0;  // deg (WGS84)
    double lon = 0.0;  // deg (WGS84)
    double alt = 0.0;  // m
    // 可选原生接收机质量与多普勒速度（<=0 / false 表示未提供，完全向后兼容）
    double pos_std_xy = -1.0;  // m (如 NMEA GST / UBX hAcc)
    double pos_std_z = -1.0;   // m (如 NMEA GST / UBX vAcc)
    double hdop = -1.0;        // HDOP
    bool has_vel = false;      // 是否提供 ENU 多普勒速度
    Vec3 vel_enu;              // m/s (东/北/天)
    double vel_std = -1.0;     // m/s (<=0 表示使用自适应估计)

    GnssData() = default;
    GnssData(double t_, int status_, double lat_, double lon_, double alt_)
        : t(t_), status(static_cast<GnssStatus>(status_)), lat(lat_), lon(lon_), alt(alt_) {}
};

struct MagData {
    double t = 0.0;
    Vec3 mag;

    MagData() = default;
    MagData(double t_, const Vec3& m) : t(t_), mag(m) {}
};

struct PoseState {
    double t = 0.0;
    SO3 R;
    Vec3 p;
    Vec3 v;
    Vec3 bg;
    Vec3 ba;
    Vec3 omega;

    void GetPose(double& x, double& y, double& z) const {
        x = p.x;
        y = p.y;
        z = p.z;
    }

    void GetRPY(double& roll, double& pitch, double& yaw) const {
        R.ToRPY(roll, pitch, yaw);
    }

    void GetVelocity(double& vx, double& vw) const {
        vx = (R.Inverse() * v).x;
        vw = omega.z;
    }
};

struct HealthStatus {
    bool imu_ok = false;
    bool odom_ok = false;
    bool mag_ok = false;
    bool mag_disturbed = false;
    bool gnss_ok = false;
    bool is_static = false;
    bool yaw_locked = false;
    bool wheel_slipping = false;
    bool rtk_slow_drift = false;
    double rtk_cusum_norm = 0.0;
    int rtk_rollbacks = 0;
    double odom_scale = 1.0;
    Vec3 est_lever_arm;
    int lever_arm_updates = 0;
    Vec3 est_odom_lever_arm;
    double est_imu_mount_yaw = 0.0;
    double est_gnss_delay = 0.0;
    bool gsf_yaw_valid = false;
    bool imu_shock = false;
    double est_imu_dt = 0.04;
    double est_gyro_var = 0.015;
    double est_acce_var = 0.12;
    double est_gnss_xy_std = 0.08;
    double est_odom_vx_std = 0.10;
    double est_mag_std = 0.35;
    double observed_max_speed = 0.5;
    int rtk_heading_count = 0;
    FusionMode mode = FusionMode::UNINITIALIZED;
};

/**
 * 极简硬件无关配置（更换机器人/传感器通常只需修改物理参数）
 */
struct Config {
    Vec3 gnss_lever_arm = Vec3(-0.05, 0.14, 0.0);  // GNSS 天线相对 IMU 安装位置 (车体系, m)
    Vec3 odom_lever_arm;                           // 驱动轮轴中心相对 IMU 安装位置 (车体系, m)
    double imu_mount_yaw_rad = 0.0;                // IMU 相对车体前进方向偏航安装角 (rad)
    double gnss_delay_sec = 0.0;                   // GNSS 传输/解算固定延迟先验 (s)
    bool use_gnss = true;
    bool use_mag = true;
    bool use_odom = true;
    bool auto_calibrate_lever_arm = true;          // 在线自动标定 GNSS 水平杆臂 (lx, ly)
    bool auto_calibrate_imu_noise = true;          // 静止段自动标定 IMU 噪底与静止门限
    bool auto_calibrate_gnss_delay = false;        // 在线自动标定 GNSS 传输延迟（默认关闭，保持原始时间戳对齐）
    bool auto_calibrate_odom_extrinsic = true;     // 在线自动标定轮轴杆臂与 IMU 安装偏航角
    double max_robot_speed = 35.0;                 // 物理最大速度上限 (m/s)
};

/**
 * 算法内部默认参数（全无量纲/自适应设计，通常无需手动调参）
 */
struct FilterOptions {
    // IMU 采样与噪声先验
    double imu_dt = 0.04;
    double max_imu_dt = 0.5;
    double gyro_var = 0.015;        // rad/s/sqrt(Hz)
    double acce_var = 0.12;         // m/s^2/sqrt(Hz)
    double bias_gyro_var = 2e-5;    // rad/s^2/sqrt(Hz)
    double bias_acce_var = 1e-3;    // m/s^3/sqrt(Hz)
    double init_bg_std = 0.005;     // rad/s（支持 0s 动态冷启动在线收敛零偏）
    double gravity_norm = 9.81;

    // 里程计与 NHC
    double odom_var = 0.10;
    double odom_lat_noise = 0.05;
    double odom_vert_noise = 0.05;
    double odom_chi2_thresh = 16.0;
    double odom_slip_vw_thresh = 0.12;
    double odom_long_dv_thresh = 0.38;     // m/s (0.25~0.5s IMU-Odom 纵向速度增量失配阈值)
    double lever_arm_prior_std = 0.40;     // m (GNSS 杆臂在线 RLS 初始先验标准差)
    double nhc_lat_noise = 0.25;
    double nhc_vert_noise = 0.12;

    // GNSS 观测
    double gnss_pos_noise = 0.08;
    double gnss_height_noise = 0.15;
    double gnss_float_pos_noise = 0.80;
    double gnss_float_height_noise = 1.50;
    double gnss_vel_noise = 0.15;
    double gnss_vel_std_min = 0.04;
    double gnss_vel_std_max = 1.00;
    double imu_clip_acce_thresh = 75.0;
    double imu_shock_da_thresh = 12.0;
    double imu_shock_dg_thresh = 4.0;
    double gnss_chi2_thresh = 25.0;
    double gnss_float_chi2_thresh = 9.0;
    bool use_gnss_float = true;

    // 重力倾角观测
    bool enable_gravity_update = true;
    double gravity_obs_noise = 0.08;
    double gravity_max_acc_err = 0.8;
    double gravity_max_gyro = 0.5;

    // 磁力计三层无量纲抗干扰
    double mag_noise = 0.35;
    double mag_rtk_locked_noise = 0.60;
    double mag_max_innov_rad = 0.55;
    double mag_norm_rel_thresh = 0.20;
    double mag_dip_thresh_rad = 12.0 * kDeg2Rad;
    double mag_gyro_consistency_thresh_rad = 4.0 * kDeg2Rad;
    double mag_disturb_cooldown_sec = 3.0;
    double mag_min_update_dt = 1.0;
    bool suspend_mag_after_rtk_lock = true;

    // 静止 ZUPT / ZARU
    double zupt_vel_noise = 0.02;
    double zaru_gyro_noise = 0.01;

    // 长时 RTK 遮挡与漂移/多径一致性保护
    bool enable_rtk_consistency_guard = true;
    double rtk_static_drift_thresh = 0.12;
    double rtk_recovery_blend_sec = 4.0;
    double rtk_max_step_pos = 0.25;
    double rtk_glr_soft_sigma = 3.2;      // 无量纲各向异性 GLR 软降权阈值 (sigma)
    double rtk_glr_reject_sigma = 4.0;    // 无量纲各向异性 GLR 硬拒收阈值 (sigma)
    double rtk_cusum_thresh = 0.38;       // m (2D 矢量 Page-CUSUM 超慢漂移基准阈值，按 GNSS 精度自适应缩放)
    double rtk_cusum_k_time = 0.003;      // m/s (时间松弛项)
    double rtk_cusum_k_dist = 0.032;      // 无量纲 (沿运动方向纵向打滑松弛项，吸收真实草地 ~3% 滑动不误报)
    double rtk_cusum_tau_sec = 100.0;     // s (指数遗忘时间常数)

    // 残差自适应噪声 (RA-EKF)
    bool enable_adaptive_noise = true;
    double adaptive_alpha_gnss = 0.92;
    double adaptive_alpha_odom = 0.95;
    double adaptive_alpha_mag = 0.95;
    double gnss_fix_xy_std_min = 0.03;
    double gnss_fix_xy_std_max = 0.40;
    double gnss_fix_z_std_min = 0.08;
    double gnss_fix_z_std_max = 0.80;
    double gnss_flt_xy_std_min = 0.30;
    double gnss_flt_xy_std_max = 3.00;
    double gnss_flt_z_std_min = 0.50;
    double gnss_flt_z_std_max = 4.00;
    double odom_vx_std_min = 0.04;
    double odom_vx_std_max = 0.50;
    double mag_std_min = 0.20;
    double mag_std_max = 1.20;

    double max_robot_speed = 35.0;
    bool update_bias_gyro = true;
    bool update_bias_acce = true;
};

}  // namespace pose_fusion

#endif  // POSE_FUSION_TYPES_HPP
