#ifndef POSE_FUSION_HPP
#define POSE_FUSION_HPP

#include "pose_fusion/guards.hpp"
#include "pose_fusion/riekf.hpp"

namespace pose_fusion {

/**
 * 纯算法双层自适应多传感器位姿融合引擎（零外部依赖、0 秒动态冷启动、即插即用）：
 *   - 局部层 (local_filter_): IMU + 轮速/NHC + 重力 + ZUPT/ZARU，绝对连续无跳变
 *   - 全局层 (global_filter_): 叠加 RTK GNSS + 三层抗干扰磁力计 + 轨迹航向对齐 + 漂移/多径防护
 */
class PoseFusion {
   public:
    explicit PoseFusion(const Config& config = Config(),
                        const FilterOptions& options = FilterOptions());

    void Reset();

    void ProcessImu(const ImuData& imu);
    void ProcessOdom(const OdomData& odom);
    void ProcessGnss(const GnssData& gnss);
    void ProcessMag(const MagData& mag);

    bool IsInitialized() const { return inited_; }
    const PoseState& GlobalState() const { return global_state_; }
    const PoseState& LocalState() const { return local_state_; }
    HealthStatus Health() const;
    FusionMode Mode() const { return mode_; }

    void SetSensorEnable(bool use_gnss, bool use_mag, bool use_odom) {
        config_.use_gnss = use_gnss;
        config_.use_mag = use_mag;
        config_.use_odom = use_odom;
    }
    void SetLeverArm(const Vec3& lever_arm) {
        config_.gnss_lever_arm = lever_arm;
        lever_cal_.Configure(config_.gnss_lever_arm, options_.lever_arm_prior_std);
    }
    void SetConfig(const Config& config) {
        config_ = config;
        options_.max_robot_speed = config_.max_robot_speed;
        lever_cal_.Configure(config_.gnss_lever_arm, options_.lever_arm_prior_std);
        delay_cal_.Configure(config_.gnss_delay_sec);
        odom_ext_cal_.Configure(config_.odom_lever_arm, config_.imu_mount_yaw_rad);
    }

   private:
    struct StateSnapshot {
        double t = 0.0;
        Vec3 p;
        Vec3 v;
        SO3 R;
        StateSnapshot() = default;
        StateSnapshot(double t_, const Vec3& p_, const Vec3& v_, const SO3& R_)
            : t(t_), p(p_), v(v_), R(R_) {}
    };

    void DynamicInit(const ImuData& first_imu);
    void UpdateMode(double t_now);
    bool LookupDelayedState(double t_query, Vec3& p_out, Vec3& v_out, SO3& R_out) const;

    Config config_;
    FilterOptions options_;

    GeoConverter geo_;
    Vec3 enu_bias_;

    RIEKF local_filter_;
    RIEKF global_filter_;

    MagGuard mag_guard_;
    OdomGuard odom_guard_;
    GnssGuard gnss_guard_;
    RtkConsistencyGuard rtk_guard_;
    TrajectoryYawAligner traj_aligner_;
    StaticDetector static_detector_;
    LeverArmCalibrator lever_cal_;
    ImuNoiseCalibrator imu_noise_cal_;
    GnssDelayEstimator delay_cal_;
    OdomExtrinsicCalibrator odom_ext_cal_;
    EkfGsfYaw gsf_yaw_;
    RingBuf<StateSnapshot, 64> state_hist_;

    bool inited_ = false;
    bool yaw_locked_ = false;
    bool mag_init_seen_ = false;
    bool has_gnss_fix_time_ = false;
    double init_time_ = 0.0;
    double last_gnss_fix_time_ = 0.0;
    bool has_prev_gsf_gnss_ = false;
    double prev_gsf_t_ = 0.0;
    Vec2 prev_gsf_body_xy_;
    int gsf_diverge_streak_ = 0;
    bool has_prev_delay_gnss_ = false;
    double prev_delay_t_ = 0.0;
    Vec2 prev_delay_raw_body_xy_;
    Vec2 prev_delay_odom_v_xy_;

    bool last_imu_valid_ = false;
    double last_imu_time_ = 0.0;
    double gyro_accum_yaw_ = 0.0;
    double last_unbiased_gz_ = 0.0;
    double last_sensor_time_ = 0.0;

    FusionMode mode_ = FusionMode::UNINITIALIZED;
    PoseState global_state_;
    PoseState local_state_;
};

}  // namespace pose_fusion

#endif  // POSE_FUSION_HPP
