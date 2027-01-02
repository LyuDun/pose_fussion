#ifndef POSE_FUSION_RIEKF_HPP
#define POSE_FUSION_RIEKF_HPP

#include "pose_fusion/types.hpp"

namespace pose_fusion {

/**
 * 15 维 SE_2(3) x R^6 右不变扩展卡尔曼滤波器 (RI-EKF)
 * 零外部依赖、零堆内存分配，状态误差 dx = [dphi, dv_I, dp_I, dbg, dba]^T。
 */
class RIEKF {
   public:
    explicit RIEKF(const FilterOptions& options = FilterOptions()) : options_(options) {
        ResetAdaptiveNoises(options);
    }

    void Init(const FilterOptions& options, const Vec3& init_bg, const Vec3& init_ba,
              const Vec3& gravity, const SO3& init_R, bool has_initial_yaw,
              double rp_std_deg = 10.0);

    bool Predict(const ImuData& imu, double odom_lin_accel_x = 0.0);
    bool ObserveGravity(const Vec3& raw_acce, const Vec3& omega, double odom_lin_accel_x = 0.0);
    bool ObserveWheelSpeed(const OdomData& odom, double odom_scale = 1.0,
                           double extra_noise_scale = 1.0, bool allow_adapt = true,
                           const Vec3& odom_lever_arm = Vec3::Zero(),
                           bool allow_hard_reject = true);
    bool ObserveNonHolonomic(double lat_noise, double vert_noise);
    bool ObserveZeroVelocity();
    bool ObserveZeroAngularRate(const Vec3& raw_gyro);
    bool ObserveGps(const Vec3& z_ant_enu, double t, const Vec3& lever_arm,
                    bool is_float, double max_expected_speed,
                    double extra_noise_scale = 1.0, bool allow_adapt = true,
                    double max_pos_step = -1.0, bool yaw_locked = true);
    bool ObserveGnssVel(const Vec3& vel_enu, const Vec3& lever_arm, bool is_float,
                        double vel_std_xy = -1.0, double extra_noise_scale = 1.0,
                        bool allow_adapt = true, bool yaw_locked = true);
    bool ObserveHeading(double heading_rad, double heading_noise,
                        double max_innov_rad = kPi, bool adapt_mag_noise = false);
    bool ObserveMag(const Vec3& raw_mag, const Vec3& hard_iron_bias,
                    double yaw_offset, double noise_override = -1.0);

    void SnapYaw(double new_yaw_rad, double new_yaw_std = 0.15);
    void ResetPosVel(const Vec3& new_p, const Vec3& new_v);
    void CorrectPosXY(const Vec2& new_xy);
    void SetImuNoise(double gyro_var, double acce_var) {
        options_.gyro_var = gyro_var;
        options_.acce_var = acce_var;
    }

    PoseState State() const {
        PoseState s;
        s.t = current_time_;
        s.R = R_;
        s.p = p_;
        s.v = v_;
        s.bg = bg_;
        s.ba = ba_;
        s.omega = last_gyro_unbiased_;
        return s;
    }

    const SO3& GetR() const { return R_; }
    const Vec3& GetPos() const { return p_; }
    const Vec3& GetVel() const { return v_; }
    const Vec3& GetBg() const { return bg_; }
    void BlendGyroBias(const Vec3& target_bg, double alpha) {
        if (!target_bg.AllFinite()) return;
        const double a = Clamp(alpha, 0.0, 1.0);
        bg_.x = Clamp(bg_.x + a * (target_bg.x - bg_.x), -0.5, 0.5);
        bg_.y = Clamp(bg_.y + a * (target_bg.y - bg_.y), -0.5, 0.5);
        bg_.z = Clamp(bg_.z + a * (target_bg.z - bg_.z), -0.5, 0.5);
    }
    const Vec3& GetBa() const { return ba_; }
    const Vec3& GetGravity() const { return g_; }
    const Vec3& GetLastGyroUnbiased() const { return last_gyro_unbiased_; }
    double GetYawStd() const { return std::sqrt(std::max(0.0, cov_(2, 2))); }
    double GetGnssXyStd() const { return std::sqrt(0.5 * (r_gnss_fix_.x + r_gnss_fix_.y)); }
    double GetOdomVxStd() const { return std::sqrt(r_odom_vx_); }
    double GetMagStd() const { return std::sqrt(r_mag_); }
    double GetEstImuDt() const { return est_imu_dt_; }
    double GetGyroVar() const { return options_.gyro_var; }
    double GetAcceVar() const { return options_.acce_var; }
    bool IsShocked() const { return current_time_ < shock_until_; }
    const FilterOptions& Options() const { return options_; }

   private:
    void ResetAdaptiveNoises(const FilterOptions& options);
    void SanitizeCovariance();

    static void UpdateAdaptiveVar(double& var, double post_resid, double post_cov_diag,
                                  double alpha, double min_std, double max_std);

    template <int M>
    bool ApplyUpdate(const Mat<M, 15>& H, const Mat<M, 1>& innov, const Mat<M, M>& R_mat,
                     Mat<M, 1>* post_cov_diag_out = nullptr, bool allow_pos_update = false);

    double current_time_ = 0.0;
    bool time_inited_ = false;
    double est_imu_dt_ = 0.04;
    bool imu_dt_inited_ = false;

    SO3 R_;
    Vec3 v_;
    Vec3 p_;
    Vec3 bg_;
    Vec3 ba_;
    Vec3 g_{0.0, 0.0, -9.81};
    Vec3 last_gyro_unbiased_;

    Mat15 cov_ = Mat15::Identity();

    Vec3 r_gnss_fix_{0.08 * 0.08, 0.08 * 0.08, 0.15 * 0.15};
    Vec3 r_gnss_flt_{0.80 * 0.80, 0.80 * 0.80, 1.50 * 1.50};
    double r_gnss_vel_ = 0.15 * 0.15;
    double r_odom_vx_ = 0.10 * 0.10;
    double r_mag_ = 0.35 * 0.35;

    bool has_prev_imu_step_ = false;
    Vec3 prev_dtheta_;
    Vec3 prev_dv_b_;
    Vec3 prev_raw_acce_;
    Vec3 prev_raw_gyro_;
    double shock_until_ = -1e9;

    bool first_gnss_ = true;
    int gnss_reject_streak_ = 0;
    Vec3 last_rejected_gnss_;
    double last_gnss_accept_time_ = 0.0;
    bool has_gnss_accept_time_ = false;

    FilterOptions options_;
};

}  // namespace pose_fusion

#endif  // POSE_FUSION_RIEKF_HPP
