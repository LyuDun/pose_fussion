#ifndef POSE_FUSION_GUARDS_HPP
#define POSE_FUSION_GUARDS_HPP

#include "pose_fusion/types.hpp"

namespace pose_fusion {

/**
 * 磁力计三层无量纲抗干扰与在线标定模块：
 *   1) 模长相对偏差 (±20%)  2) 磁倾角偏差 (±12°)  3) 陀螺-磁变化率一致性 (±4°)
 *   4) 8 方位扇区在线硬铁标定 + RTK 偏角对齐 + 更新降频限流
 */
class MagGuard {
   public:
    void Configure(const FilterOptions& options);
    void Initialize(bool has_mag, double init_norm, double init_dip);
    void Reset();

    bool Process(double t, const Vec3& raw_mag, double roll, double pitch, double est_yaw,
                 double gyro_accum_yaw, Vec3& bias_out, double& raw_heading_out);
    void AlignWithRtkHeading(double t, double rtk_heading_rad);

    bool IsDisturbed(double t) const { return t < disturbed_until_; }
    bool CanUpdateFilter(double t) const { return (t - last_filter_update_time_) >= options_.mag_min_update_dt; }
    void MarkFilterUpdated(double t) { last_filter_update_time_ = t; }
    bool HasMag() const { return has_ref_; }
    double GetYawOffset() const { return mag_yaw_offset_; }

   private:
    void UpdateHardIron(const Vec3& raw_mag, double est_yaw);

    struct HistSample {
        double t = 0.0;
        double mag_hdg = 0.0;
        double gyro_yaw = 0.0;
        HistSample() = default;
        HistSample(double t_, double m_, double g_) : t(t_), mag_hdg(m_), gyro_yaw(g_) {}
    };

    FilterOptions options_;
    bool has_ref_ = false;
    double ref_norm_ = 0.0;
    double ref_dip_ = 0.0;

    bool mag_minmax_inited_ = false;
    double mag_min_x_ = 0.0, mag_max_x_ = 0.0;
    double mag_min_y_ = 0.0, mag_max_y_ = 0.0;
    int angle_bins_mask_ = 0;
    bool hard_iron_ready_ = false;
    Vec3 hard_iron_bias_;

    double mag_yaw_offset_ = 0.0;
    bool has_raw_heading_ = false;
    double last_raw_heading_ = 0.0;
    double last_mag_time_ = 0.0;
    double last_filter_update_time_ = -1e9;
    bool has_mag_time_ = false;

    double disturbed_until_ = -1e9;
    double clean_since_ = 0.0;
    bool clean_timer_inited_ = false;
    RingBuf<HistSample, 64> rate_window_;
};

/**
 * 轮速计健康监测、刹车防误判掉线检测、打滑跟踪与在线尺度标定
 */
class OdomGuard {
   public:
    void Reset();
    void Update(double t, double vx, double vw, double last_gyro_z,
                double recent_gnss_speed, bool imu_calm = false);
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
 * GNSS 速度跟踪与直线段 RTK 航向提取模块
 */
class GnssGuard {
   public:
    void Reset();
    void AddGyroDeltaYaw(double dyaw) { accum_dyaw_ += dyaw; }

    bool OnAcceptedFix(double t, const Vec3& body_pos, double est_gnss_xy_std,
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
    void ResetAnchor(double t, const Vec3& pos, OdomGuard& odom_guard);

    bool has_fix_ = false;
    double last_fix_time_ = 0.0;
    Vec3 last_body_pos_;
    double recent_speed_ = 0.0;
    double observed_max_speed_ = 0.5;

    bool anchor_valid_ = false;
    double anchor_time_ = 0.0;
    Vec3 anchor_pos_;
    double accum_dyaw_ = 0.0;
    int heading_count_ = 0;
};

/**
 * RTK 运动学一致性保护：静止慢漂拦截、双窗口斜坡/多径检测与长失锁平滑恢复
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

    EvalResult Evaluate(double t, const Vec3& gnss_body_pos, const Vec3& local_p,
                        double global_yaw, double local_yaw, bool yaw_locked,
                        bool is_static, bool is_float,
                        bool odom_fresh_healthy, bool odom_scale_converged,
                        const FilterOptions& options, bool odom_recently_slipped = false);

    void OnAccepted(double t, const Vec3& gnss_body_pos, const Vec3& local_p,
                    double global_yaw, double local_yaw, bool yaw_locked, bool is_clean);

   private:
    struct CleanSample {
        double t = 0.0;
        Vec2 gnss_xy;
        Vec2 local_xy;
        CleanSample() = default;
        CleanSample(double t_, const Vec2& g_, const Vec2& l_) : t(t_), gnss_xy(g_), local_xy(l_) {}
    };

    Vec2 RotateLocalToGlobal(const Vec2& v) const {
        const double c = std::cos(psi_gl_);
        const double s = std::sin(psi_gl_);
        return Vec2(c * v.x - s * v.y, s * v.x + c * v.y);
    }

    bool has_clean_ = false;
    bool has_psi_ = false;
    double psi_gl_ = 0.0;
    double last_clean_time_ = 0.0;
    Vec3 last_clean_gnss_;
    Vec3 last_clean_local_;

    bool has_seen_gnss_ = false;
    double last_seen_gnss_time_ = 0.0;

    bool has_streak_ = false;
    double streak_anchor_time_ = 0.0;
    Vec2 streak_anchor_gnss_;
    Vec2 streak_anchor_local_;
    double last_raw_time_ = 0.0;
    Vec2 last_raw_gnss_;
    Vec2 last_raw_local_;
    int consistent_step_streak_ = 0;

    double smooth_recovery_until_ = -1e9;
    RingBuf<CleanSample, 32> clean_hist_;
};

/**
 * 曲线/直线/倒车通用的 2D Procrustes 轨迹航向对齐器
 */
class TrajectoryYawAligner {
   public:
    void Reset();
    void PushSample(double t, const Vec2& gnss_body_xy, const Vec2& local_xy);
    bool TryAlign(double local_yaw, double& yaw_aligned_out, double& yaw_std_out);

   private:
    struct PairSample {
        double t = 0.0;
        Vec2 gnss_xy;
        Vec2 local_xy;
        PairSample() = default;
        PairSample(double t_, const Vec2& g_, const Vec2& l_) : t(t_), gnss_xy(g_), local_xy(l_) {}
    };

    RingBuf<PairSample, 32> buf_;
};

/**
 * 无需预静止的自适配多传感器静止检测器
 */
class StaticDetector {
   public:
    void Configure(double gyro_thresh = 0.035, double acce_thresh = 0.25);
    void Reset();
    bool Update(const Vec3& gyro_unbiased, const Vec3& acce_unbiased, double g_norm,
                bool odom_fresh_healthy, double odom_vx, double odom_vw,
                bool gnss_fresh, double gnss_speed, double lin_acce_norm = -1.0);

    bool IsStatic() const { return is_static_; }
    bool IsImuCalm() const { return calm_count_ >= 8; }

   private:
    double gyro_thresh_ = 0.035;
    double acce_thresh_ = 0.25;
    int calm_count_ = 0;
    bool is_static_ = false;
};

}  // namespace pose_fusion

#endif  // POSE_FUSION_GUARDS_HPP
