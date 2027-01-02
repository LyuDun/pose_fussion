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
 * 轮速计健康监测、刹车防误判掉线检测、旋转/纵向/顶死空转检测与在线尺度标定
 */
class OdomGuard {
   public:
    void Reset();
    void AccumulateImuAccelX(double dt, double lin_ax_body);
    void Update(double t, double vx, double vw, double last_gyro_z,
                double recent_gnss_speed, bool gnss_fresh, bool imu_calm = false,
                double slip_vw_thresh = 0.12, double long_dv_thresh = 0.38,
                double acce_var = 0.12);
    void UpdateScale(double dist_gnss_xy, double dist_odom_raw, double avg_odom_vx,
                     double gnss_xy_std = 0.05);

    bool HasOdom() const { return has_odom_; }
    bool IsHealthy() const { return healthy_; }
    bool IsSlipping(double gyro_z, double thresh = 0.12) const {
        return has_odom_ && healthy_ && std::fabs(last_vw_ - gyro_z) > thresh;
    }
    bool IsSlippingAt(double t, double gyro_z, double thresh = 0.12) const {
        return has_odom_ && healthy_ &&
               ((std::fabs(last_vw_ - gyro_z) > thresh) || (t < long_slip_until_) || stalled_spin_);
    }
    double SlipNoiseScale(double t, double gyro_z, double thresh = 0.12) const {
        (void)gyro_z;
        (void)thresh;
        const double r = (has_odom_ && healthy_) ? rot_slip_scale_ : 1.0;
        const double l = (t < long_slip_until_ || stalled_spin_) ? long_slip_scale_ : 1.0;
        return std::max(r, l);
    }
    bool IsStalledSpin() const { return stalled_spin_; }
    bool RecentlySlipped(double t_now, double window_sec = 2.0) const {
        return (t_now - last_slip_time_) < window_sec;
    }
    bool RecentlyLongSlipped(double t_now, double window_sec = 2.5) const {
        return (t_now - last_long_slip_time_) < window_sec;
    }
    bool IsFreshAndHealthy(double t_now, double max_age = 0.5) const {
        return has_odom_ && healthy_ && (t_now - last_time_) < max_age;
    }
    double GetLastVx() const { return last_vx_; }
    double GetLastVw() const { return last_vw_; }
    double GetLinAccelX() const { return lin_accel_x_; }
    double GetScale() const { return odom_scale_; }
    double GetScaleStd() const { return std::sqrt(scale_var_); }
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
    struct VelSample {
        double t = 0.0;
        double vx = 0.0;
        double imu_dv = 0.0;
        VelSample() = default;
        VelSample(double t_, double vx_, double dv_) : t(t_), vx(vx_), imu_dv(dv_) {}
    };

    bool has_odom_ = false;
    bool healthy_ = true;
    double last_time_ = 0.0;
    double last_vx_ = 0.0;
    double last_vw_ = 0.0;
    double lin_accel_x_ = 0.0;
    double last_slip_time_ = -1e9;
    double last_long_slip_time_ = -1e9;
    int zero_fault_count_ = 0;

    // 旋转/纵向瞬态打滑与顶死持续空转检测
    double imu_dv_accum_ = 0.0;
    double rot_slip_scale_ = 1.0;
    double long_slip_scale_ = 1.0;
    double long_slip_until_ = -1e9;
    int long_dv_streak_ = 0;
    int stall_spin_count_ = 0;
    double stall_spin_dur_ = 0.0;
    bool stalled_spin_ = false;
    RingBuf<VelSample, 32> vel_win_;

    double odom_scale_ = 1.0;
    double scale_var_ = 0.40 * 0.40;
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
    void UpdateRawFixSpeed(double t, const Vec3& body_pos, double max_robot_speed);

    bool OnAcceptedFix(double t, const Vec3& body_pos, double est_gnss_xy_std,
                       double max_robot_speed, OdomGuard& odom_guard,
                       double current_yaw, bool allow_blind_first_lock,
                       double& rtk_heading_out, double& heading_std_out,
                       double& seg_dist_out, double& seg_odom_dist_out, double& seg_mean_ovx_out);

    bool IsFresh(double t_now, double max_age = 2.0) const {
        return has_fix_ && (t_now - last_fix_time_) < max_age;
    }
    bool HasRawFixFresh(double t_now, double max_age = 2.0) const {
        return has_raw_fix_ && (t_now - last_raw_fix_time_) < max_age;
    }
    bool HasRawSpeedFresh(double t_now, double max_age = 2.0) const {
        return has_raw_fix_ && raw_speed_valid_ && (t_now - last_raw_fix_time_) < max_age;
    }
    double GetRawSpeed(double t_now) const {
        return (has_raw_fix_ && (t_now - last_raw_fix_time_) < 2.5) ? raw_speed_ : recent_speed_;
    }
    double GetRecentSpeed() const { return recent_speed_; }
    double GetObservedMaxSpeed() const { return observed_max_speed_; }
    int GetHeadingCount() const { return heading_count_; }
    void IncrementHeadingCount() { ++heading_count_; }

   private:
    struct RawPosSample {
        double t = 0.0;
        Vec2 xy;
        RawPosSample() = default;
        RawPosSample(double t_, const Vec2& xy_) : t(t_), xy(xy_) {}
    };

    void ResetAnchor(double t, const Vec3& pos, OdomGuard& odom_guard);

    bool has_fix_ = false;
    double last_fix_time_ = 0.0;
    Vec3 last_body_pos_;
    double recent_speed_ = 0.0;
    double observed_max_speed_ = 0.5;

    bool has_raw_fix_ = false;
    bool raw_speed_valid_ = false;
    double last_raw_fix_time_ = 0.0;
    double raw_speed_ = 0.0;
    RingBuf<RawPosSample, 32> raw_speed_win_;

    bool anchor_valid_ = false;
    double anchor_time_ = 0.0;
    Vec3 anchor_pos_;
    double accum_dyaw_ = 0.0;
    int heading_count_ = 0;
};

/**
 * RTK 运动学一致性保护（统一 2x2 各向异性多尺度 GLR + 白化 2D Page-CUSUM + 可选多普勒核验）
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
        bool has_rollback = false;
        Vec2 rollback_pos_xy;
    };

    void Reset();
    void OnImuTurnGap();

    EvalResult Evaluate(double t, const Vec3& gnss_body_pos, const Vec3& local_p,
                        const Vec2& curr_global_p_xy,
                        double global_yaw, double local_yaw, bool yaw_locked,
                        bool is_static, bool is_float,
                        bool odom_fresh_healthy, double odom_scale_std,
                        double gnss_xy_std, double yaw_std_rad,
                        const FilterOptions& options, bool odom_recently_long_slip = false,
                        bool has_gnss_vel = false, const Vec2& gnss_vel_xy = Vec2::Zero());

    void OnAccepted(double t, const Vec3& gnss_body_pos, const Vec3& local_p,
                    const Vec2& global_p_xy,
                    double global_yaw, double local_yaw, bool yaw_locked, bool is_clean);

    bool IsSlowDriftActive() const { return slow_drift_active_; }
    double GetCusumNorm() const { return std::max(cusum_vec_.Norm(), doppler_cusum_.Norm()); }
    int GetRollbackCount() const { return rollback_count_; }

   private:
    struct Anchor {
        double t = 0.0;
        Vec2 gnss_xy;
        Vec2 local_xy;
        Vec2 global_p_xy;
        double cum_path = 0.0;
        double local_yaw = 0.0;
        Anchor() = default;
        Anchor(double t_, const Vec2& g_, const Vec2& l_, const Vec2& gp_, double c_, double ly_ = 0.0)
            : t(t_), gnss_xy(g_), local_xy(l_), global_p_xy(gp_), cum_path(c_), local_yaw(ly_) {}
    };

    Vec2 RotateLocalToGlobal(const Vec2& v) const {
        const double c = std::cos(psi_gl_);
        const double s = std::sin(psi_gl_);
        return Vec2(c * v.x - s * v.y, s * v.x + c * v.y);
    }

    static double ComputeNormalizedSigma(const Vec2& r, const Vec2& dpl, double dL, double dt,
                                         double gnss_xy_std, double odom_scale_std, double yaw_std,
                                         double net_dyaw = 0.0);

    void PushAnchor(double t, const Vec2& g_xy, const Vec2& l_xy, const Vec2& gp_xy,
                    double cum_path, double local_yaw);

    bool has_clean_ = false;
    bool has_psi_ = false;
    double psi_gl_ = 0.0;
    double last_clean_time_ = 0.0;
    double last_clean_path_ = 0.0;
    double last_clean_local_yaw_ = 0.0;
    Vec3 last_clean_gnss_;
    Vec3 last_clean_local_;
    Vec2 last_clean_global_p_;
    int rollback_count_ = 0;

    double cum_path_len_ = 0.0;
    bool has_prev_local_ = false;
    Vec2 prev_local_xy_;

    bool has_seen_fixed_ = false;
    double last_seen_fixed_time_ = 0.0;

    bool has_streak_ = false;
    double streak_anchor_time_ = 0.0;
    double streak_anchor_path_ = 0.0;
    Vec2 streak_anchor_gnss_;
    Vec2 streak_anchor_local_;
    double last_raw_time_ = 0.0;
    Vec2 last_raw_gnss_;
    Vec2 last_raw_local_;
    int consistent_step_streak_ = 0;

    double smooth_recovery_until_ = -1e9;
    RingBuf<Anchor, 24> anchors_;

    // 白化 2D 矢量 Page-CUSUM + 可选多普勒速度交叉核验
    Vec2 cusum_vec_;
    Vec2 pending_cusum_vec_;
    bool has_pending_cusum_ = false;
    bool slow_drift_active_ = false;
    bool rollback_done_this_episode_ = false;

    bool has_doppler_prev_ = false;
    double last_doppler_t_ = 0.0;
    Vec2 last_doppler_gnss_xy_;
    Vec2 last_doppler_vel_xy_;
    Vec2 doppler_cusum_;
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
    void UpdateThresholds(double gyro_thresh, double acce_thresh);
    void Reset();
    bool Update(const Vec3& gyro_unbiased, const Vec3& acce_unbiased, double g_norm,
                bool odom_fresh_healthy, double odom_vx, double odom_vw,
                bool gnss_fresh, double gnss_speed, double lin_acce_norm = -1.0,
                double dt = 0.04);

    bool IsStatic() const { return is_static_; }
    bool IsImuCalm() const { return calm_count_ >= 3 && calm_dur_ >= 0.28; }

   private:
    double gyro_thresh_ = 0.035;
    double acce_thresh_ = 0.25;
    int calm_count_ = 0;
    double calm_dur_ = 0.0;
    bool is_static_ = false;
};

/**
 * GNSS 水平杆臂 (lx, ly) 在线 2x2 RLS 自标定器（转弯角速度激励，收敛后自动冻结）
 */
class LeverArmCalibrator {
   public:
    void Configure(const Vec3& init_lever, double wide_prior_std = 0.40);
    void ResetAnchor();
    bool Update(double t, const Vec2& z_ant_xy, const Vec2& local_xy,
                double global_yaw, double local_yaw, double gnss_xy_std);

    const Vec3& GetLeverArm() const { return lever_; }
    int GetUpdates() const { return updates_; }
    bool IsPriorTight() const { return P_(0, 0) < 0.08 * 0.08 && P_(1, 1) < 0.08 * 0.08; }

   private:
    Vec3 lever_;
    Mat2 P_ = Mat2::Identity() * (0.40 * 0.40);
    double wide_prior_std_ = 0.40;
    int mismatch_streak_ = 0;
    int updates_ = 0;

    bool has_anchor_ = false;
    double anchor_t_ = 0.0;
    Vec2 anchor_z_xy_;
    Vec2 anchor_local_xy_;
    double anchor_gyaw_ = 0.0;
    double anchor_lyaw_ = 0.0;
};

/**
 * 静止段 IMU 噪底 (gyro_var, acce_var) 与静止门限在线 Welford 自标定器
 */
class ImuNoiseCalibrator {
   public:
    void Reset();
    void ResetBlock();
    bool PushStaticSample(const Vec3& gyro, const Vec3& acce, double dt,
                          double& gyro_thresh_out, double& acce_thresh_out,
                          double& gyro_var_out, double& acce_var_out);

   private:
    int count_ = 0;
    Vec3 mean_g_;
    Vec3 m2_g_;
    Vec3 mean_a_;
    Vec3 m2_a_;

    int blocks_ = 0;
    double est_gyro_std_ = 0.0;
    double est_acce_std_ = 0.0;
};

/**
 * GNSS 传输/解算延迟在线 1D Kalman 估计器（零堆分配，带失配自愈）
 */
class GnssDelayEstimator {
   public:
    void Configure(double init_delay_sec = 0.0);
    void Reset();
    void UpdateFromAccel(const Vec2& v_gnss_raw, const Vec2& v_odom_mid,
                         const Vec2& a_odom_w, double vel_std);
    double GetDelay() const { return delay_; }

   private:
    double delay_ = 0.0;
    double var_ = 0.015 * 0.015;
    int mismatch_streak_ = 0;
};

/**
 * 轮轴杆臂 l_odo 与 IMU 安装偏航角在线自标定器（紧先验 + 失配自愈）
 */
class OdomExtrinsicCalibrator {
   public:
    void Configure(const Vec3& init_odom_lever = Vec3::Zero(), double init_mount_yaw = 0.0);
    void Reset();
    void UpdateOdomLever(double omega_z, const Vec2& v_gnss_body_xy,
                         double odom_vx_scaled, double vel_std);
    void UpdateMountYaw(const Vec2& a_chassis_xy, const Vec2& a_imu_lvl_xy);

    const Vec3& GetOdomLever() const { return odom_lever_; }
    double GetMountYaw() const { return mount_yaw_; }

   private:
    Vec3 odom_lever_;
    double var_lx_ = 0.02 * 0.02;
    double var_ly_ = 0.02 * 0.02;
    int lever_mis_x_ = 0;
    int lever_mis_y_ = 0;
    int lever_updates_ = 0;

    double mount_yaw_ = 0.0;
    double var_yaw_ = 0.02 * 0.02;
    int yaw_mis_ = 0;
    int yaw_mis_sign_ = 0;
    int yaw_updates_ = 0;
};

/**
 * 5 假设高斯和航向滤波器 EKFGSF_yaw（源自 PX4-EKF2，零堆分配）
 * 无磁、无轮速、倒车起步或强磁异常后快速锁定/自愈绝对航向
 */
class EkfGsfYaw {
   public:
    static constexpr int kNumModels = 5;

    EkfGsfYaw() { Reset(); }
    void Reset();
    void Predict(double dt, double ax_lvl, double ay_lvl, double gz_lvl,
                 double acce_var, double gyro_var);
    void UpdateVel(double vE_meas, double vN_meas, double vel_std);
    bool GetYaw(double& yaw_out, double& yaw_std_out) const;
    bool IsValid() const;

   private:
    struct Model {
        double vE = 0.0;
        double vN = 0.0;
        double yaw = 0.0;
        Mat3 P = Mat3::Identity();
        double w = 0.2;
    };

    Model models_[kNumModels];
    int vel_updates_ = 0;
    double accel_energy_ = 0.0;
};

}  // namespace pose_fusion

#endif  // POSE_FUSION_GUARDS_HPP
