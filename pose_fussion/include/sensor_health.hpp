#ifndef POSE_FUSSION_SENSOR_HEALTH_HPP
#define POSE_FUSSION_SENSOR_HEALTH_HPP

#include <deque>

#include "common/eigen_types.h"
#include "common/math_utils.h"
#include "pose_fussion_struct.hpp"

namespace pose_fusion {

/**
 * 磁力计三层无量纲抗干扰与在线标定模块：
 *   1) 磁场模长相对偏差门控 (±20%)
 *   2) 磁倾角偏差门控 (±12°)
 *   3) 滑窗陀螺-磁力计航向变化率一致性门控 (|Δyaw_mag - Δyaw_gyro| > 4°) + 冷却窗口
 *   4) 8方位扇区在线 XY 硬铁偏置标定 + 干净场缓慢基准自适应 + RTK 偏角对齐
 * 全部阈值为无量纲或角度，兼容 ||m||~1.0 Gauss 与 ||m||~6000 ADC 等任意传感器量纲。
 */
class MagGuard {
   public:
    void Configure(const RIEKF_Options& options);
    void Initialize(bool has_mag, double init_norm, double init_dip);
    void Reset();

    /// 处理一帧磁力计读数，返回是否通过三层抗干扰检查并输出补偿后的观测角
    bool Process(double t, const Vec3d& raw_mag, double roll, double pitch, double est_yaw,
                 double gyro_accum_yaw, Vec3d& bias_out, double& raw_heading_out);

    /// 利用干净的 RTK 航向缓慢校准磁偏角/安装偏角
    void AlignWithRtkHeading(double t, double rtk_heading_rad);

    bool IsDisturbed(double t) const { return t < disturbed_until_; }
    bool CanUpdateFilter(double t) const { return (t - last_filter_update_time_) >= options_.mag_min_update_dt_; }
    void MarkFilterUpdated(double t) { last_filter_update_time_ = t; }
    bool HasMag() const { return has_ref_; }
    bool HasFreshRawHeading() const { return has_raw_heading_; }
    double GetYawOffset() const { return mag_yaw_offset_; }
    Vec3d GetHardIronBias() const { return hard_iron_ready_ ? hard_iron_bias_ : Vec3d::Zero(); }
    double GetLastRawHeading() const { return last_raw_heading_; }

   private:
    void UpdateHardIron(const Vec3d& raw_mag, double est_yaw);

   private:
    struct HistSample {
        double t = 0.0;
        double mag_hdg = 0.0;
        double gyro_yaw = 0.0;
        HistSample(double t_in, double m_in, double g_in)
            : t(t_in), mag_hdg(m_in), gyro_yaw(g_in) {}
    };

    RIEKF_Options options_;
    bool has_ref_ = false;
    double ref_norm_ = 0.0;
    double ref_dip_ = 0.0;

    bool mag_minmax_inited_ = false;
    double mag_min_x_ = 0.0, mag_max_x_ = 0.0;
    double mag_min_y_ = 0.0, mag_max_y_ = 0.0;
    int angle_bins_mask_ = 0;
    bool hard_iron_ready_ = false;
    Vec3d hard_iron_bias_ = Vec3d::Zero();

    double mag_yaw_offset_ = 0.0;
    bool has_raw_heading_ = false;
    double last_raw_heading_ = 0.0;
    double last_mag_time_ = 0.0;
    double last_filter_update_time_ = -1e9;
    bool has_mag_time_ = false;

    double disturbed_until_ = -1e9;
    double clean_since_ = 0.0;
    bool clean_timer_inited_ = false;
    std::deque<HistSample> rate_window_;
};

/**
 * 轮速计健康监测、卡死全0故障检测与在线尺度标定模块
 */
class OdomGuard {
   public:
    void Reset();
    void Update(double t, double vx, double vw, double last_gyro_z, double recent_gnss_speed,
                bool imu_calm = false);
    void UpdateScale(double dist_gnss_xy, double dist_odom_raw, double avg_odom_vx);

    bool HasOdom() const { return has_odom_; }
    bool IsHealthy() const { return healthy_; }
    bool IsSlipping(double gyro_z, double thresh = 0.12) const {
        return has_odom_ && healthy_ && std::fabs(last_vw_ - gyro_z) > thresh;
    }
    bool RecentlySlipped(double t_now, double window_sec = 2.0) const {
        return (t_now - last_slip_time_) < window_sec;
    }
    bool IsFreshAndHealthy(double t_now, double max_age = 0.5) const {
        return has_odom_ && healthy_ && (t_now - last_time_) < max_age;
    }
    double GetLastVx() const { return last_vx_; }
    double GetLastVw() const { return last_vw_; }
    double GetScale() const { return odom_scale_; }
    int GetScaleUpdates() const { return scale_updates_; }
    double ConsumeSegmentDist() {
        const double d = seg_dist_;
        seg_dist_ = 0.0;
        return d;
    }
    void ResetSegment() {
        seg_dist_ = 0.0;
        seg_vx_sum_ = 0.0;
        seg_samples_ = 0;
    }
    double GetSegmentMeanVx() const {
        return (seg_samples_ > 0) ? (seg_vx_sum_ / static_cast<double>(seg_samples_)) : 0.0;
    }
    int GetSegmentSamples() const { return seg_samples_; }

   private:
    bool has_odom_ = false;
    bool healthy_ = true;
    double last_time_ = 0.0;
    double last_vx_ = 0.0;
    double last_vw_ = 0.0;
    double last_slip_time_ = -1e9;
    int zero_fault_count_ = 0;

    double odom_scale_ = 1.0;
    int scale_updates_ = 0;

    double seg_dist_ = 0.0;
    double seg_vx_sum_ = 0.0;
    int seg_samples_ = 0;
};

/**
 * GNSS 状态跟踪、自适应最大速度与直线段 RTK 航向提取模块
 */
class GnssGuard {
   public:
    void Reset();
    void AddGyroDeltaYaw(double dyaw) { accum_dyaw_ += dyaw; }

    /// 传入已通过野值检查的固定解车体位置，若满足直线运动条件则返回有效 RTK 航向
    bool OnAcceptedFix(double t, const Vec3d& body_pos, double est_gnss_xy_std,
                       double max_robot_speed, OdomGuard& odom_guard,
                       double current_yaw, bool allow_blind_first_lock,
                       double& rtk_heading_out, double& heading_std_out,
                       double& seg_dist_out, double& seg_odom_dist_out, double& seg_mean_ovx_out);

    bool IsFresh(double t_now, double max_age = 2.0) const {
        return has_fix_ && (t_now - last_fix_time_) < max_age;
    }
    double GetRecentSpeed() const { return recent_speed_; }
    double GetObservedMaxSpeed() const { return observed_max_speed_; }
    int GetHeadingCount() const { return heading_count_; }
    void IncrementHeadingCount() { ++heading_count_; }

   private:
    void ResetAnchor(double t, const Vec3d& pos, OdomGuard& odom_guard_ref);

   private:
    bool has_fix_ = false;
    double last_fix_time_ = 0.0;
    Vec3d last_body_pos_ = Vec3d::Zero();
    double recent_speed_ = 0.0;
    double observed_max_speed_ = 0.5;

    bool anchor_valid_ = false;
    double anchor_time_ = 0.0;
    Vec3d anchor_pos_ = Vec3d::Zero();
    double accum_dyaw_ = 0.0;
    int heading_count_ = 0;
};

/**
 * RTK 运动学一致性保护模块：
 *   - 静止慢漂拦截（防止 status=4 下数米级缓慢漂移）
 *   - 局部里程计增量一致性检查（短时+长时双窗口，识别慢速斜坡漂移与多径振荡）
 *   - 区分真实长失锁恢复与持续漂移，恢复期启用平滑步长限幅
 */
class RtkConsistencyGuard {
   public:
    struct EvalResult {
        bool accept = true;
        bool allow_heading = true;
        bool allow_adapt = true;
        bool is_clean = true;
        double extra_noise_scale = 1.0;
        double max_pos_step = -1.0;
    };

    void Reset();

    EvalResult Evaluate(double t, const Vec3d& gnss_body_pos, const Vec3d& local_p,
                        double global_yaw, double local_yaw, bool yaw_locked,
                        bool is_static, bool is_float,
                        bool odom_fresh_healthy, bool odom_scale_converged,
                        const RIEKF_Options& options,
                        bool odom_recently_slipped = false);

    void OnAccepted(double t, const Vec3d& gnss_body_pos, const Vec3d& local_p,
                    double global_yaw, double local_yaw, bool yaw_locked,
                    bool is_clean);

    bool InSmoothRecovery(double t) const { return t < smooth_recovery_until_; }

   private:
    struct CleanSample {
        double t = 0.0;
        Vec2d gnss_xy = Vec2d::Zero();
        Vec2d local_xy = Vec2d::Zero();
        CleanSample(double t_in, const Vec2d& g_in, const Vec2d& l_in)
            : t(t_in), gnss_xy(g_in), local_xy(l_in) {}
    };

    Vec2d RotateLocalToGlobal(const Vec2d& v) const {
        const double c = std::cos(psi_gl_);
        const double s = std::sin(psi_gl_);
        return Vec2d(c * v.x() - s * v.y(), s * v.x() + c * v.y());
    }

   private:
    bool has_clean_ = false;
    bool has_psi_ = false;
    double psi_gl_ = 0.0;
    double last_clean_time_ = 0.0;
    Vec3d last_clean_gnss_ = Vec3d::Zero();
    Vec3d last_clean_local_ = Vec3d::Zero();

    bool has_seen_gnss_ = false;
    double last_seen_gnss_time_ = 0.0;

    bool has_streak_ = false;
    double streak_anchor_time_ = 0.0;
    Vec2d streak_anchor_gnss_ = Vec2d::Zero();
    Vec2d streak_anchor_local_ = Vec2d::Zero();
    double last_raw_time_ = 0.0;
    Vec2d last_raw_gnss_ = Vec2d::Zero();
    Vec2d last_raw_local_ = Vec2d::Zero();
    int consistent_step_streak_ = 0;

    double smooth_recovery_until_ = -1e9;
    std::deque<CleanSample> clean_hist_;
};

/**
 * 曲线/直线通用轨迹航向对齐器（2D Procrustes 复数旋转拟合）：
 *   无需直行假设，无磁力计冷启动下在弯道/直线/倒车中均可快速锁定全局航向。
 */
class TrajectoryYawAligner {
   public:
    void Reset();
    void PushSample(double t, const Vec2d& gnss_body_xy, const Vec2d& local_xy);
    bool TryAlign(double local_yaw, double& yaw_aligned_out, double& yaw_std_out);

   private:
    struct PairSample {
        double t = 0.0;
        Vec2d gnss_xy = Vec2d::Zero();
        Vec2d local_xy = Vec2d::Zero();
        PairSample(double t_in, const Vec2d& g_in, const Vec2d& l_in)
            : t(t_in), gnss_xy(g_in), local_xy(l_in) {}
    };

    std::deque<PairSample> buf_;
};

/**
 * 自适应多传感器静止检测器（可自动退化到仅 IMU 模式）
 */
class StaticDetector {
   public:
    void Configure(double static_gyro_std, double static_acce_std);
    void Reset();

    bool Update(const Vec3d& gyro_unbiased, const Vec3d& acce_unbiased, double g_norm,
                bool odom_fresh_healthy, double odom_vx, double odom_vw,
                bool gnss_fresh, double gnss_speed);

    bool IsStatic() const { return is_static_; }
    bool IsImuCalm() const { return calm_count_ >= 8; }

   private:
    double gyro_thresh_ = 0.025;
    double acce_thresh_ = 0.20;
    int calm_count_ = 0;
    bool is_static_ = false;
};

}  // namespace pose_fusion

#endif  // POSE_FUSSION_SENSOR_HEALTH_HPP
