#include "pose_fussion.hpp"

#include <cmath>
#include <iostream>

namespace pose_fusion {

PoseFussion::PoseFussion(const RobotBasicConfig& config) : config_(config) {}

PoseFussion::~PoseFussion() = default;

void PoseFussion::EnableRawDataAdapter(bool enable, bool fix_legacy_ddmm) {
    use_raw_adapter_ = enable;
    RawDataAdapterOptions adapter_opts;
    adapter_opts.enable_clock_unwrap_ = enable;
    adapter_opts.fix_legacy_ddmm_bug_ = fix_legacy_ddmm;
    raw_adapter_.SetOptions(adapter_opts);
    raw_adapter_.Reset();
}

void PoseFussion::FinalizeInit() {
    options_ = RIEKF_Options();
    options_.imu_dt_ = imu_init_.GetEstImuDt();
    options_.max_imu_dt_ = math::Clamp(10.0 * options_.imu_dt_, 0.25, 1.0);
    options_.max_robot_speed_ = config_.max_robot_speed;

    // 根据初始化期实测静态噪声与采样周期自动推导连续时间 IMU 噪声下限
    const double sqrt_dt = std::sqrt(std::max(1e-4, options_.imu_dt_));
    const double static_gyro_std = std::sqrt(std::max(0.0, imu_init_.GetCovGyro().maxCoeff()));
    const double static_acce_std = std::sqrt(std::max(0.0, imu_init_.GetCovAcce().maxCoeff()));
    options_.gyro_var_ = math::Clamp(static_gyro_std * sqrt_dt, 0.012, 0.10);
    options_.acce_var_ = math::Clamp(static_acce_std * sqrt_dt, 0.10, 0.60);

    const bool has_init_yaw = config_.use_mag && imu_init_.HasMag();
    // 无磁力计时保留初始横滚与俯仰，航向角设为 0，并将 yaw 初始方差设大以支持冷启动大误差收敛
    SO3 init_R_final = imu_init_.GetInitR();
    if (!has_init_yaw) {
        double r = 0.0, p = 0.0, y = 0.0;
        math::RotationToRPY(init_R_final.matrix(), r, p, y);
        init_R_final = math::RPYToSO3(r, p, 0.0);
    }

    local_filter_.SetInitialConditions(options_, imu_init_.GetInitBg(), imu_init_.GetInitBa(),
                                       imu_init_.GetGravity(), init_R_final, has_init_yaw);
    global_filter_.SetInitialConditions(options_, imu_init_.GetInitBg(), imu_init_.GetInitBa(),
                                        imu_init_.GetGravity(), init_R_final, has_init_yaw);

    mag_guard_.Configure(options_);
    mag_guard_.Initialize(has_init_yaw, imu_init_.GetInitMagNorm(), imu_init_.GetInitMagDip());
    odom_guard_.Reset();
    gnss_guard_.Reset();
    rtk_guard_.Reset();
    traj_aligner_.Reset();
    static_detector_.Configure(static_gyro_std, static_acce_std);

    gyro_accum_yaw_ = 0.0;
    last_unbiased_gz_ = 0.0;
    last_imu_valid_ = false;
    mag_init_seen_ = has_init_yaw;
    yaw_locked_ = has_init_yaw;
    has_gnss_fix_time_ = false;
    last_gnss_fix_time_ = 0.0;
    global_state_ = global_filter_.GetNominalState();
    local_state_ = local_filter_.GetNominalState();
    imu_inited_ = true;
    mode_ = FusionMode::IMU_ONLY;
}

void PoseFussion::InitProcess(const IMU& imu, const Mag& magnet) {
    if (imu_inited_) {
        return;
    }

    IMU clean_imu = imu;
    if (use_raw_adapter_ && !raw_adapter_.SanitizeIMU(imu, clean_imu)) {
        return;
    }

    const bool mag_valid_input = config_.use_mag && magnet.mag_.allFinite() && (magnet.mag_.norm() >= 1e-3);
    if (mag_valid_input) {
        Mag clean_mag = magnet;
        if (!use_raw_adapter_ || raw_adapter_.SanitizeMag(magnet, clean_mag)) {
            imu_init_.AddIMUMag(clean_imu, clean_mag);
        } else {
            imu_init_.AddIMU(clean_imu);
        }
    } else {
        imu_init_.AddIMU(clean_imu);
    }

    if (imu_init_.InitSuccess() && !imu_inited_) {
        FinalizeInit();
    }
}

void PoseFussion::UpdateCurrentMode(double t_now) {
    if (!imu_inited_) {
        mode_ = FusionMode::UNINITIALIZED;
        return;
    }
    const bool g_ok = config_.use_gnss && gnss_guard_.IsFresh(t_now, 2.0);
    const bool o_ok = config_.use_odom && odom_guard_.IsFreshAndHealthy(t_now, 0.5);
    if (g_ok && o_ok) {
        mode_ = FusionMode::FULL_RTK;
    } else if (g_ok) {
        mode_ = FusionMode::GNSS_IMU_ONLY;
    } else if (o_ok) {
        mode_ = FusionMode::DEAD_RECKONING;
    } else {
        mode_ = FusionMode::IMU_ONLY;
    }
}

void PoseFussion::IMUProcess(const IMU& imu) {
    if (!imu_inited_) {
        return;
    }

    IMU clean_imu = imu;
    if (use_raw_adapter_ && !raw_adapter_.SanitizeIMU(imu, clean_imu)) {
        return;
    }

    double dt = 0.0;
    if (last_imu_valid_) {
        dt = clean_imu.timestamp_ - last_imu_time_;
    }

    const bool pred_ok_g = global_filter_.Predict(clean_imu);
    const bool pred_ok_l = local_filter_.Predict(clean_imu);
    if (!pred_ok_g && !pred_ok_l) {
        return;
    }

    last_imu_time_ = clean_imu.timestamp_;
    last_sensor_time_ = clean_imu.timestamp_;
    last_imu_valid_ = true;

    const Vec3d gyro_unbiased = global_filter_.GetLastGyroUnbiased();
    const Vec3d acce_unbiased = clean_imu.acce_ - global_filter_.GetBa();
    last_unbiased_gz_ = gyro_unbiased.z();

    if (dt > 0.0 && dt < global_filter_.GetOptions().max_imu_dt_) {
        const double dyaw = last_unbiased_gz_ * dt;
        gyro_accum_yaw_ += dyaw;
        gnss_guard_.AddGyroDeltaYaw(dyaw);
    }

    const bool odom_ok = config_.use_odom && odom_guard_.IsFreshAndHealthy(clean_imu.timestamp_, 0.5);
    const bool gnss_ok = config_.use_gnss && gnss_guard_.IsFresh(clean_imu.timestamp_, 2.0);
    const bool is_static = static_detector_.Update(
        gyro_unbiased, acce_unbiased, global_filter_.GetGravity().norm(),
        odom_ok, odom_guard_.GetLastVx(), odom_guard_.GetLastVw(),
        gnss_ok, gnss_guard_.GetRecentSpeed());

    if (is_static) {
        global_filter_.ObserveZeroVelocity();
        global_filter_.ObserveZeroAngularRate(clean_imu.gyro_);
        local_filter_.ObserveZeroVelocity();
        local_filter_.ObserveZeroAngularRate(clean_imu.gyro_);
    } else if (!odom_ok) {
        // 无里程计或里程计故障时，施加弱侧向/垂向非完整性约束
        global_filter_.ObserveNonHolonomic(options_.nhc_lat_noise_, options_.nhc_vert_noise_);
        local_filter_.ObserveNonHolonomic(options_.nhc_lat_noise_, options_.nhc_vert_noise_);
    }

    UpdateCurrentMode(clean_imu.timestamp_);
    global_state_ = global_filter_.GetNominalState();
    local_state_ = local_filter_.GetNominalState();
}

void PoseFussion::GNSSProcess(const GNSS& gnss) {
    if (!config_.use_gnss || !imu_inited_) {
        return;
    }

    GNSS clean_gnss = gnss;
    if (use_raw_adapter_ && !raw_adapter_.SanitizeGNSS(gnss, clean_gnss)) {
        return;
    }

    const bool is_fixed = (clean_gnss.status_ == GpsStatusType::GNSS_FIXED_SOLUTION);
    const bool is_float = (clean_gnss.status_ == GpsStatusType::GNSS_FLOAT_SOLUTION);
    if (!is_fixed && !(is_float && options_.use_gnss_float_)) {
        return;
    }

    if (!ConvertGps2UTMOnlyTrans(clean_gnss)) {
        return;
    }

    // 首个固定解初始化地图原点，与已有推算位置无缝衔接
    if (!first_gnss_set_) {
        if (!is_fixed) {
            return;
        }
        const Vec3d cur_p = global_filter_.GetPose();
        origin_ = clean_gnss.utm_pose_.translation() - global_filter_.GetR() * config_.gnss_lever_arm - cur_p;
        first_gnss_set_ = true;
    }

    clean_gnss.utm_pose_.translation() -= origin_;

    const Vec3d local_p = local_filter_.GetPose();
    double lr = 0.0, lp = 0.0, local_yaw = 0.0;
    math::RotationToRPY(local_filter_.GetR().matrix(), lr, lp, local_yaw);
    double gr = 0.0, gp = 0.0, global_yaw = 0.0;
    math::RotationToRPY(global_filter_.GetR().matrix(), gr, gp, global_yaw);

    const Vec3d body_pos_pre = clean_gnss.utm_pose_.translation() - global_filter_.GetR() * config_.gnss_lever_arm;
    const bool odom_fresh_healthy = config_.use_odom && odom_guard_.IsFreshAndHealthy(clean_gnss.unix_time_, 1.0);
    const bool odom_scale_converged = (odom_guard_.GetScaleUpdates() >= 5);

    const RtkConsistencyGuard::EvalResult rtk_eval = rtk_guard_.Evaluate(
        clean_gnss.unix_time_, body_pos_pre, local_p, global_yaw, local_yaw, yaw_locked_,
        static_detector_.IsStatic(), is_float, odom_fresh_healthy, odom_scale_converged,
        options_, odom_guard_.RecentlySlipped(clean_gnss.unix_time_, 2.0));
    if (!rtk_eval.accept) {
        return;
    }

    const bool accepted = global_filter_.ObserveGps(
        clean_gnss, config_.gnss_lever_arm, is_float, gnss_guard_.GetObservedMaxSpeed(),
        rtk_eval.extra_noise_scale, rtk_eval.allow_adapt, rtk_eval.max_pos_step, yaw_locked_);
    if (!accepted) {
        return;
    }

    gnss_inited_ = true;
    last_sensor_time_ = clean_gnss.unix_time_;

    if (is_fixed) {
        const Vec3d body_pos = clean_gnss.utm_pose_.translation() - global_filter_.GetR() * config_.gnss_lever_arm;
        double r = 0.0, p = 0.0, yaw = 0.0;
        math::RotationToRPY(global_filter_.GetR().matrix(), r, p, yaw);

        if (rtk_eval.is_clean) {
            last_gnss_fix_time_ = clean_gnss.unix_time_;
            has_gnss_fix_time_ = true;
        }

        if (rtk_eval.allow_heading) {
            double rtk_heading = 0.0, rtk_hdg_std = 0.1, seg_dist = 0.0, seg_odom_dist = 0.0, seg_mean_ovx = 0.0;
            const bool allow_blind_lock = !mag_init_seen_;
            const bool got_straight_hdg = gnss_guard_.OnAcceptedFix(
                clean_gnss.unix_time_, body_pos, global_filter_.GetGnssXyStd(),
                config_.max_robot_speed, odom_guard_, yaw, allow_blind_lock,
                rtk_heading, rtk_hdg_std, seg_dist, seg_odom_dist, seg_mean_ovx);

            // 干净直线段在线标定轮速比例因子
            if (seg_dist > 0.0 && std::fabs(seg_odom_dist) > 0.0) {
                odom_guard_.UpdateScale(seg_dist, seg_odom_dist, seg_mean_ovx);
            }

            // 健康轮速下优先使用 2D Procrustes 曲线/直线通用轨迹对齐器
            double use_heading = rtk_heading;
            double use_std = rtk_hdg_std;
            bool have_heading = got_straight_hdg;
            if (odom_fresh_healthy) {
                traj_aligner_.PushSample(clean_gnss.unix_time_, body_pos.head<2>(), local_p.head<2>());
                double traj_hdg = 0.0, traj_std = 0.1;
                if (traj_aligner_.TryAlign(local_yaw, traj_hdg, traj_std)) {
                    use_heading = traj_hdg;
                    use_std = traj_std;
                    have_heading = true;
                }
            }

            if (have_heading) {
                const bool was_unlocked = !yaw_locked_;
                const double yaw_diff = std::fabs(math::WrapToPi(use_heading - yaw));
                const bool need_snap = was_unlocked ||
                                       ((gnss_guard_.GetHeadingCount() == 0) &&
                                        (yaw_diff > 35.0 * math::kDEG2RAD) &&
                                        (global_filter_.GetYawStd() > 25.0 * math::kDEG2RAD));
                bool heading_used = false;
                if (need_snap) {
                    global_filter_.SnapYaw(use_heading, use_std);
                    if (was_unlocked) {
                        const Vec3d synced_p = clean_gnss.utm_pose_.translation() -
                                               global_filter_.GetR() * config_.gnss_lever_arm;
                        Vec3d synced_v = global_filter_.GetWorldVelocity();
                        if (odom_fresh_healthy) {
                            const Vec3d v_local_b = local_filter_.GetR().inverse() * local_filter_.GetWorldVelocity();
                            synced_v = global_filter_.GetR() * v_local_b;
                        }
                        global_filter_.ResetPosVel(synced_p, synced_v);
                    }
                    heading_used = true;
                } else {
                    const double max_innov = (gnss_guard_.GetHeadingCount() == 0) ? M_PI : 0.8;
                    heading_used = global_filter_.ObserveHeading(use_heading, use_std, max_innov, false);
                }

                if (heading_used) {
                    yaw_locked_ = true;
                    gnss_guard_.IncrementHeadingCount();
                    if (config_.use_mag) {
                        mag_guard_.AlignWithRtkHeading(clean_gnss.unix_time_, use_heading);
                    }
                }
            }
        }

        double pr = 0.0, pp = 0.0, post_yaw = 0.0;
        math::RotationToRPY(global_filter_.GetR().matrix(), pr, pp, post_yaw);
        rtk_guard_.OnAccepted(clean_gnss.unix_time_, body_pos, local_p, post_yaw, local_yaw,
                              yaw_locked_, rtk_eval.is_clean);
    }

    UpdateCurrentMode(clean_gnss.unix_time_);
    global_state_ = global_filter_.GetNominalState();
}

void PoseFussion::OdomProcess(const Odom& odom) {
    Odom clean_odom = odom;
    if (use_raw_adapter_ && !raw_adapter_.SanitizeOdom(odom, clean_odom)) {
        return;
    }

    if (!imu_inited_) {
        imu_init_.AddOdom(clean_odom);
        return;
    }

    odom_guard_.Update(clean_odom.timestamp_, clean_odom.vx_, clean_odom.vw_,
                       last_unbiased_gz_, gnss_guard_.GetRecentSpeed(),
                       static_detector_.IsImuCalm());
    last_sensor_time_ = clean_odom.timestamp_;

    if (!config_.use_odom || !odom_guard_.IsHealthy()) {
        return;
    }

    const double scale = odom_guard_.GetScale();
    const bool is_slipping = odom_guard_.IsSlipping(last_unbiased_gz_, options_.odom_slip_vw_thresh_);
    const double slip_noise_scale = is_slipping ? 4.0 : 1.0;
    const bool allow_adapt = !is_slipping;
    // 全局航向尚未锁定且 GNSS 在线时，不向全局层注入错误航向上的轮速，避免初始位置拉偏
    if (yaw_locked_ || !config_.use_gnss) {
        global_filter_.ObserveWheelSpeed(clean_odom, scale, slip_noise_scale, allow_adapt);
    }
    local_filter_.ObserveWheelSpeed(clean_odom, scale, slip_noise_scale, allow_adapt);

    UpdateCurrentMode(clean_odom.timestamp_);
    global_state_ = global_filter_.GetNominalState();
    local_state_ = local_filter_.GetNominalState();
}

void PoseFussion::MagProcess(const Mag& magnet) {
    if (!config_.use_mag || !imu_inited_) {
        return;
    }

    Mag clean_mag = magnet;
    if (use_raw_adapter_ && !raw_adapter_.SanitizeMag(magnet, clean_mag)) {
        return;
    }

    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    math::RotationToRPY(global_filter_.GetR().matrix(), roll, pitch, yaw);

    Vec3d bias_out = Vec3d::Zero();
    double raw_hdg_out = 0.0;
    const bool mag_clean = mag_guard_.Process(
        clean_mag.timestamp_, clean_mag.mag_, roll, pitch, yaw, gyro_accum_yaw_,
        bias_out, raw_hdg_out);
    if (!mag_clean) {
        return;
    }

    // RTK 航向已锁定且近期仍在 15 分钟窗口内时挂起磁力计融合（仅保留干扰监测）
    if (options_.suspend_mag_after_rtk_lock_ && gnss_guard_.GetHeadingCount() >= 2 &&
        has_gnss_fix_time_ && (clean_mag.timestamp_ - last_gnss_fix_time_) < 900.0) {
        return;
    }

    // 磁力计降频更新，降低相关噪声对陀螺积分航向的长期拖拽
    if (!mag_guard_.CanUpdateFilter(clean_mag.timestamp_)) {
        return;
    }

    // RTK 航向已稳定收敛后自动降低磁力计权重，仅防止静止慢漂
    const double noise_override = (gnss_guard_.GetHeadingCount() >= 2)
                                      ? std::max(global_filter_.GetMagStd(), options_.mag_rtk_locked_noise_)
                                      : -1.0;

    global_filter_.ObserveMag(clean_mag, bias_out, mag_guard_.GetYawOffset(), noise_override);
    mag_guard_.MarkFilterUpdated(clean_mag.timestamp_);
    global_state_ = global_filter_.GetNominalState();
}

void PoseFussion::GetPose(double& x, double& y, double& z) const {
    global_state_.GetPose(x, y, z);
}

void PoseFussion::GetRotation(double& roll, double& pitch, double& yaw) const {
    global_state_.GetRollPitchYaw(roll, pitch, yaw);
}

void PoseFussion::GetVelocity(double& vx, double& vw) const {
    global_state_.GetVelocity(vx, vw);
}

void PoseFussion::GetLocalPose(double& x, double& y, double& z) const {
    local_state_.GetPose(x, y, z);
}

void PoseFussion::GetLocalRotation(double& roll, double& pitch, double& yaw) const {
    local_state_.GetRollPitchYaw(roll, pitch, yaw);
}

void PoseFussion::GetLocalVelocity(double& vx, double& vw) const {
    local_state_.GetVelocity(vx, vw);
}

FusionMode PoseFussion::GetFusionMode() const {
    return mode_;
}

SensorHealthStatus PoseFussion::GetSensorHealth() const {
    SensorHealthStatus st;
    st.imu_ok = imu_inited_;
    st.odom_ok = config_.use_odom && odom_guard_.IsFreshAndHealthy(last_sensor_time_, 0.5);
    st.mag_ok = config_.use_mag && mag_guard_.HasMag();
    st.mag_disturbed = mag_guard_.IsDisturbed(last_sensor_time_);
    st.gnss_ok = config_.use_gnss && gnss_guard_.IsFresh(last_sensor_time_, 2.0);
    st.is_static = static_detector_.IsStatic();
    st.odom_scale = odom_guard_.GetScale();
    st.est_imu_dt = global_filter_.GetEstImuDt();
    st.est_gnss_xy_std = global_filter_.GetGnssXyStd();
    st.est_odom_vx_std = global_filter_.GetOdomVxStd();
    st.est_mag_std = global_filter_.GetMagStd();
    st.observed_max_speed = gnss_guard_.GetObservedMaxSpeed();
    st.rtk_heading_count = gnss_guard_.GetHeadingCount();
    st.mode = mode_;
    return st;
}

}  // namespace pose_fusion
