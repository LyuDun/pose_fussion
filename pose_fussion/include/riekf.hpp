#ifndef POSE_FUSSION_RIEKF_HPP
#define POSE_FUSSION_RIEKF_HPP

#include "common/eigen_types.h"
#include "common/gnss.h"
#include "common/imu.h"
#include "common/mag.h"
#include "common/math_utils.h"
#include "common/nav_state.h"
#include "common/odom.h"
#include "pose_fussion_struct.hpp"

namespace pose_fusion {

/**
 * 15维 SE_2(3) x R^6 右不变扩展卡尔曼滤波器 (RI-EKF)
 * 借鉴 Barrau & Bonnabel (invariant-ekf) 与 Akhlaghi RA-EKF 残差自适应噪声估计。
 *
 * 状态: (R, v, p) in SE_2(3), (bg, ba) in R^6, 世界重力 g = (0, 0, -9.81) 固定。
 * 右不变误差: dx = [dphi, dv_I, dp_I, dbg, dba]^T in R^15
 * 约定: x_true = Exp(dx) * x_est（偏置为加法更新）。
 */
class RIEKF {
   public:
    using Mat15d = Eigen::Matrix<double, 15, 15, Eigen::DontAlign>;
    using Vec15d = Eigen::Matrix<double, 15, 1, Eigen::DontAlign>;
    using Mat3_15d = Eigen::Matrix<double, 3, 15, Eigen::DontAlign>;
    using Mat2_15d = Eigen::Matrix<double, 2, 15, Eigen::DontAlign>;
    using Mat1_15d = Eigen::Matrix<double, 1, 15, Eigen::RowMajor | Eigen::DontAlign>;

    explicit RIEKF(const RIEKF_Options& options = RIEKF_Options()) : options_(options) {
        ResetAdaptiveNoises(options);
    }

    /// 设置初始条件（has_initial_yaw=false 时将 yaw 初始方差设为 (90°)^2 以便大误差冷启动收敛）
    void SetInitialConditions(const RIEKF_Options& options, const Vec3d& init_bg, const Vec3d& init_ba,
                              const Vec3d& gravity, const SO3& init_R, bool has_initial_yaw = true);

    /// IMU 中值积分预测 + 2阶状态转移与 SE_2(3) 连续过程噪声 + 可选重力倾角校正
    bool Predict(const IMU& imu);

    /// 恒定雅可比重力方向观测（仅校正 roll/pitch，无 yaw 耦合）
    bool ObserveGravity(const Vec3d& raw_acce, const Vec3d& omega);

    /// 车体坐标系轮速计 + NHC(vy=0, vz=0) 观测（对姿态误差完全不变）
    bool ObserveWheelSpeed(const Odom& odom, double odom_scale = 1.0,
                           double extra_noise_scale = 1.0, bool allow_adapt = true);

    /// 无里程计/掉线时的弱非完整性约束 (vy=0, vz=0)
    bool ObserveNonHolonomic(double lat_noise, double vert_noise);

    /// 车体坐标系零速观测 (ZUPT)
    bool ObserveZeroVelocity();

    /// 静止零角速度观测 (ZARU)
    bool ObserveZeroAngularRate(const Vec3d& raw_gyro);

    /// GPS 位置观测（含杆臂外参、物理跳变野值拦截、Huber 平滑、恢复步长限幅及 RA-EKF 自适应噪声）
    bool ObserveGps(const GNSS& gnss, const Vec3d& lever_arm, bool is_float, double max_expected_speed,
                    double extra_noise_scale = 1.0, bool allow_adapt = true,
                    double max_pos_step = -1.0, bool yaw_locked = true);

    /// 航向角观测（精确左扰动雅可比 + 可选 RA-EKF 自适应噪声）
    bool ObserveHeading(double heading_rad, double heading_noise, double max_innov_rad = M_PI,
                        bool adapt_mag_noise = false);

    /// 磁力计航向观测（倾角补偿 + ENU atan2(mx, my) + 自适应噪声）
    bool ObserveMag(const Mag& magnet, const Vec3d& hard_iron_bias, double yaw_offset,
                    double noise_override = -1.0);

    /// 大航向误差冷启动锁定：原地旋转 R 与 v（不移动 p），并重置 yaw 协方差
    void SnapYaw(double new_yaw_rad, double new_yaw_std = 0.15);

    /// 首次航向锁定瞬间同步全局位置与速度，消除未锁定阶段错误航向积分残留
    void ResetPosVel(const Vec3d& new_p, const Vec3d& new_v);

    /// Accessors
    NavStatef GetNominalState() const {
        return NavStatef(current_time_, R_, p_, v_, bg_, ba_, last_gyro_unbiased_);
    }

    SO3 GetR() const { return R_; }
    Vec3d GetPose() const { return p_; }
    Vec3d GetWorldVelocity() const { return v_; }
    Vec3d GetBg() const { return bg_; }
    Vec3d GetBa() const { return ba_; }
    Vec3d GetGravity() const { return g_; }
    Vec3d GetLastGyroUnbiased() const { return last_gyro_unbiased_; }
    double GetYawStd() const { return std::sqrt(std::max(0.0, cov_(2, 2))); }
    double GetCurrentTime() const { return current_time_; }
    const RIEKF_Options& GetOptions() const { return options_; }

    double GetGnssXyStd() const { return std::sqrt(0.5 * (r_gnss_fix_.x() + r_gnss_fix_.y())); }
    double GetOdomVxStd() const { return std::sqrt(r_odom_vx_); }
    double GetMagStd() const { return std::sqrt(r_mag_); }
    double GetEstImuDt() const { return est_imu_dt_; }

    void SetGpsTimeBase(double t) {
        last_gnss_accept_time_ = t;
        has_gnss_accept_time_ = true;
    }

   private:
    void ResetAdaptiveNoises(const RIEKF_Options& options);

    static void UpdateAdaptiveVar(double& var, double post_resid, double post_cov_diag,
                                  double alpha, double min_std, double max_std);

    template <int M>
    bool ApplyUpdate(const Eigen::Matrix<double, M, 15, (M == 1 ? Eigen::RowMajor : Eigen::ColMajor) | Eigen::DontAlign>& H,
                     const Eigen::Matrix<double, M, 1, Eigen::DontAlign>& innov,
                     const Eigen::Matrix<double, M, M, Eigen::DontAlign>& R_mat,
                     Eigen::Matrix<double, M, 1, Eigen::DontAlign>* post_cov_diag_out = nullptr);

   private:
    double current_time_ = 0.0;
    bool time_inited_ = false;
    double est_imu_dt_ = 0.04;
    bool imu_dt_inited_ = false;

    /// SE_2(3) x R^6 名义状态
    SO3 R_;
    Vec3d v_ = Vec3d::Zero();
    Vec3d p_ = Vec3d::Zero();
    Vec3d bg_ = Vec3d::Zero();
    Vec3d ba_ = Vec3d::Zero();
    Vec3d g_{0.0, 0.0, -9.81};
    Vec3d last_gyro_unbiased_ = Vec3d::Zero();

    /// 右不变误差协方差
    Mat15d cov_ = Mat15d::Identity();

    /// 在线自适应测量方差 (RA-EKF)
    Vec3d r_gnss_fix_{0.08 * 0.08, 0.08 * 0.08, 0.15 * 0.15};
    Vec3d r_gnss_flt_{0.80 * 0.80, 0.80 * 0.80, 1.50 * 1.50};
    double r_odom_vx_ = 0.10 * 0.10;
    double r_mag_ = 0.35 * 0.35;

    /// GNSS 异常跳变保护
    bool first_gnss_ = true;
    int gnss_reject_streak_ = 0;
    Vec3d last_rejected_gnss_ = Vec3d::Zero();
    double last_gnss_accept_time_ = 0.0;
    bool has_gnss_accept_time_ = false;

    RIEKF_Options options_;
};

}  // namespace pose_fusion

#endif  // POSE_FUSSION_RIEKF_HPP
