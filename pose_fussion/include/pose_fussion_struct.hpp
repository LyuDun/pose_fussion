#ifndef POSE_FUSSION_STRUCT_HPP
#define POSE_FUSSION_STRUCT_HPP

#include "common/eigen_types.h"
#include "common/math_utils.h"

namespace pose_fusion {

enum class FusionMode {
    UNINITIALIZED = 0,
    FULL_RTK = 1,
    DEAD_RECKONING = 2,
    GNSS_IMU_ONLY = 3,
    IMU_ONLY = 4,
};

struct SensorHealthStatus {
    bool imu_ok = false;
    bool odom_ok = false;
    bool mag_ok = false;
    bool mag_disturbed = false;
    bool gnss_ok = false;
    bool is_static = false;
    double odom_scale = 1.0;
    double est_imu_dt = 0.04;
    double est_gnss_xy_std = 0.08;
    double est_odom_vx_std = 0.10;
    double est_mag_std = 0.35;
    double observed_max_speed = 0.5;
    int rtk_heading_count = 0;
    FusionMode mode = FusionMode::UNINITIALIZED;
};

/**
 * 极简硬件无关配置（更换机器人/传感器时通常只需修改此处物理参数）
 * 所有噪声方差、采样周期、速度门限、轮速尺度与磁干扰门限均在运行期自动适配。
 */
struct RobotBasicConfig {
    RobotBasicConfig() = default;
    Vec3d gnss_lever_arm = Vec3d(-0.05, 0.14, 0.0);  // GNSS 天线相对 IMU 中心安装位置 (车体系, m)
    bool use_gnss = true;                            // 是否启用 GNSS（缺失时自动降级）
    bool use_mag = true;                             // 是否启用磁力计（缺失/受干扰时自动降级）
    bool use_odom = true;                            // 是否启用轮速计（缺失/掉线时自动降级）
    double max_robot_speed = 35.0;                   // 物理最大速度上限 (m/s)，同时兼容低速机器人与高速车辆
};

}  // namespace pose_fusion

struct RIEKF_Options {
    RIEKF_Options() = default;

    /// IMU 采样与连续时间噪声先验（运行期自动识别 dt 并结合静止噪声设定下限）
    double imu_dt_ = 0.04;
    double max_imu_dt_ = 0.5;
    double gyro_var_ = 0.015;       // rad/s/sqrt(Hz)
    double acce_var_ = 0.12;        // m/s^2/sqrt(Hz)
    double bias_gyro_var_ = 2e-5;   // rad/s^2/sqrt(Hz)
    double bias_acce_var_ = 1e-3;   // m/s^3/sqrt(Hz)
    double init_bg_std_ = 0.002;    // rad/s

    /// 里程计与 NHC 噪声先验（车体系）
    double odom_var_ = 0.10;
    double odom_lat_noise_ = 0.05;
    double odom_vert_noise_ = 0.05;
    double odom_chi2_thresh_ = 16.0;

    /// 无里程计或里程计掉线时的弱非完整性约束
    double nhc_lat_noise_ = 0.25;
    double nhc_vert_noise_ = 0.12;

    /// RTK GNSS 噪声先验
    double gnss_pos_noise_ = 0.08;
    double gnss_height_noise_ = 0.15;
    double gnss_float_pos_noise_ = 0.80;
    double gnss_float_height_noise_ = 1.50;
    double gnss_chi2_thresh_ = 25.0;
    double gnss_float_chi2_thresh_ = 9.0;
    bool use_gnss_float_ = true;

    /// 重力倾角观测
    bool enable_gravity_update_ = true;
    double gravity_obs_noise_ = 0.08;
    double gravity_max_acc_err_ = 0.8;
    double gravity_max_gyro_ = 0.5;

    /// 磁力计与三层抗干扰门限（全无量纲/角度阈值，兼容任意磁场量纲）
    double mag_noise_ = 0.35;
    double mag_rtk_locked_noise_ = 0.60;
    double mag_max_innov_rad_ = 0.55;
    double mag_norm_rel_thresh_ = 0.20;
    double mag_dip_thresh_rad_ = 12.0 * pose_fusion::math::kDEG2RAD;
    double mag_gyro_consistency_thresh_rad_ = 4.0 * pose_fusion::math::kDEG2RAD;
    double mag_disturb_cooldown_sec_ = 3.0;
    double mag_min_update_dt_ = 1.0;
    bool suspend_mag_after_rtk_lock_ = true;

    /// 长时间 RTK 遮挡与漂移/多径一致性保护
    bool enable_rtk_consistency_guard_ = true;
    double rtk_static_drift_thresh_ = 0.12;
    double rtk_recovery_blend_sec_ = 4.0;
    double rtk_max_step_pos_ = 0.25;

    /// 轮速转向打滑检测门限 (|odom.vw - gyro_z|, rad/s)
    double odom_slip_vw_thresh_ = 0.12;

    /// 静止 ZUPT / ZARU
    double zupt_vel_noise_ = 0.02;
    double zaru_gyro_noise_ = 0.01;

    /// 残差驱动自适应测量噪声 (RA-EKF) 配置与安全上下界
    bool enable_adaptive_noise_ = true;
    double adaptive_alpha_gnss_ = 0.92;
    double adaptive_alpha_odom_ = 0.95;
    double adaptive_alpha_mag_ = 0.95;

    double gnss_fix_xy_std_min_ = 0.03;
    double gnss_fix_xy_std_max_ = 0.40;
    double gnss_fix_z_std_min_ = 0.08;
    double gnss_fix_z_std_max_ = 0.80;
    double gnss_flt_xy_std_min_ = 0.30;
    double gnss_flt_xy_std_max_ = 3.00;
    double gnss_flt_z_std_min_ = 0.50;
    double gnss_flt_z_std_max_ = 4.00;
    double odom_vx_std_min_ = 0.04;
    double odom_vx_std_max_ = 0.50;
    double mag_std_min_ = 0.20;
    double mag_std_max_ = 1.20;

    /// 速度上限（用于自适应物理跳变门限与直线航向提取）
    double max_robot_speed_ = 35.0;

    /// 其他配置
    bool update_bias_gyro_ = true;
    bool update_bias_acce_ = true;
};

using ESKF_Options = RIEKF_Options;

struct StaticIMUInitOptions {
    StaticIMUInitOptions() = default;
    double init_time_seconds_ = 3.0;
    int init_queue_max_size_ = 500;
    double static_odom_v_ = 0.05;
    double static_odom_vw_ = 0.05;
    double max_static_gyro_var = 0.05;
    double max_static_acce_var = 0.05;
    double gravity_norm_ = 9.81;
    bool use_speed_for_static_checking_ = false;
};

#endif  // POSE_FUSSION_STRUCT_HPP
