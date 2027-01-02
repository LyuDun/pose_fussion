#include "pose_fusion/pose_fusion.hpp"

namespace pose_fusion {

PoseFusion::PoseFusion(const Config& config, const FilterOptions& options)
    : config_(config), options_(options) {
    options_.max_robot_speed = config_.max_robot_speed;
}

void PoseFusion::Reset() {
    geo_.Reset();
    enu_bias_.SetZero();
    mag_guard_.Reset();
    odom_guard_.Reset();
    gnss_guard_.Reset();
    rtk_guard_.Reset();
    traj_aligner_.Reset();
    static_detector_.Reset();
    lever_cal_.Configure(config_.gnss_lever_arm, options_.lever_arm_prior_std);
    imu_noise_cal_.Reset();

    inited_ = false;
    yaw_locked_ = false;
    mag_init_seen_ = false;
    has_gnss_fix_time_ = false;
    init_time_ = 0.0;
    last_gnss_fix_time_ = 0.0;
    last_imu_valid_ = false;
    last_imu_time_ = 0.0;
    gyro_accum_yaw_ = 0.0;
    last_unbiased_gz_ = 0.0;
    last_sensor_time_ = 0.0;
    mode_ = FusionMode::UNINITIALIZED;
    global_state_ = PoseState();
    local_state_ = PoseState();
}

void PoseFusion::DynamicInit(const ImuData& first_imu) {
    options_.max_robot_speed = config_.max_robot_speed;

    // 0 秒动态初始化：有合理重力分量时即刻估计初始横滚/俯仰，航向与零偏由运行期自动收敛
    double roll = 0.0, pitch = 0.0;
    if (std::fabs(first_imu.acce.Norm() - options_.gravity_norm) < 2.5) {
        roll = std::atan2(first_imu.acce.y, first_imu.acce.z);
        pitch = std::atan2(-first_imu.acce.x, std::hypot(first_imu.acce.y, first_imu.acce.z));
    }
    const SO3 init_R = SO3::FromRPY(roll, pitch, 0.0);
    const Vec3 gravity(0.0, 0.0, -options_.gravity_norm);

    local_filter_.Init(options_, Vec3::Zero(), Vec3::Zero(), gravity, init_R, false, 10.0);
    global_filter_.Init(options_, Vec3::Zero(), Vec3::Zero(), gravity, init_R, false, 10.0);
    local_filter_.Predict(first_imu);
    global_filter_.Predict(first_imu);

    mag_guard_.Configure(options_);
    mag_guard_.Reset();
    odom_guard_.Reset();
    gnss_guard_.Reset();
    rtk_guard_.Reset();
    traj_aligner_.Reset();
    static_detector_.Configure(0.035, 0.25);
    lever_cal_.Configure(config_.gnss_lever_arm, options_.lever_arm_prior_std);
    imu_noise_cal_.Reset();

    init_time_ = first_imu.t;
    last_imu_time_ = first_imu.t;
    last_sensor_time_ = first_imu.t;
    last_imu_valid_ = true;
    gyro_accum_yaw_ = 0.0;
    last_unbiased_gz_ = 0.0;
    yaw_locked_ = false;
    mag_init_seen_ = false;
    has_gnss_fix_time_ = false;
    inited_ = true;
    mode_ = FusionMode::IMU_ONLY;
    global_state_ = global_filter_.State();
    local_state_ = local_filter_.State();
}

void PoseFusion::UpdateMode(double t_now) {
    if (!inited_) {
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

void PoseFusion::ProcessImu(const ImuData& imu) {
    if (!imu.gyro.AllFinite() || !imu.acce.AllFinite() || !std::isfinite(imu.t)) return;

    if (!inited_) {
        DynamicInit(imu);
        return;
    }

    const double dt = last_imu_valid_ ? (imu.t - last_imu_time_) : 0.0;
    const bool pred_g = global_filter_.Predict(imu);
    const bool pred_l = local_filter_.Predict(imu);
    if (!pred_g && !pred_l) return;

    last_imu_time_ = imu.t;
    last_sensor_time_ = imu.t;
    last_imu_valid_ = true;

    const Vec3 gyro_unbiased = global_filter_.GetLastGyroUnbiased();
    const Vec3 acce_unbiased = imu.acce - global_filter_.GetBa();
    last_unbiased_gz_ = gyro_unbiased.z;

    if (dt > 0.0 && dt < global_filter_.Options().max_imu_dt) {
        const double dyaw = last_unbiased_gz_ * dt;
        gyro_accum_yaw_ += dyaw;
        gnss_guard_.AddGyroDeltaYaw(dyaw);
        const Vec3 a_b_lin = acce_unbiased + local_filter_.GetR().Inverse() * local_filter_.GetGravity();
        odom_guard_.AccumulateImuAccelX(dt, a_b_lin.x);
    }

    const bool odom_ok = config_.use_odom && odom_guard_.IsFreshAndHealthy(imu.t, 0.5);
    const bool gnss_ok = config_.use_gnss && gnss_guard_.IsFresh(imu.t, 2.0);
    const double lin_acce_norm = (global_filter_.GetR() * acce_unbiased + global_filter_.GetGravity()).Norm();
    const bool is_static = static_detector_.Update(
        gyro_unbiased, acce_unbiased, global_filter_.GetGravity().Norm(),
        odom_ok, odom_guard_.GetLastVx(), odom_guard_.GetLastVw(),
        gnss_ok, gnss_guard_.GetRecentSpeed(), lin_acce_norm);

    if (is_static) {
        if (config_.auto_calibrate_imu_noise) {
            double g_th = 0.0, a_th = 0.0, g_var = 0.0, a_var = 0.0;
            if (imu_noise_cal_.PushStaticSample(imu.gyro, imu.acce, global_filter_.GetEstImuDt(),
                                                g_th, a_th, g_var, a_var)) {
                static_detector_.UpdateThresholds(g_th, a_th);
                global_filter_.SetImuNoise(g_var, a_var);
                local_filter_.SetImuNoise(g_var, a_var);
            }
        }
        global_filter_.ObserveZeroVelocity();
        global_filter_.ObserveZeroAngularRate(imu.gyro);
        local_filter_.ObserveZeroVelocity();
        local_filter_.ObserveZeroAngularRate(imu.gyro);
    } else {
        imu_noise_cal_.ResetBlock();
        if (!odom_ok && dt > 0.0) {
            // 采样率无关 NHC（归一化到等效 25 Hz 连续时间信息强度，兼容 25/50/100/400 Hz IMU）
            const double rate_scale = std::sqrt(Clamp(0.04 / dt, 1.0, 25.0));
            const double lat_s = options_.nhc_lat_noise * rate_scale;
            const double vert_s = options_.nhc_vert_noise * rate_scale;
            if (yaw_locked_) {
                global_filter_.ObserveNonHolonomic(lat_s, vert_s);
            }
            local_filter_.ObserveNonHolonomic(lat_s, vert_s);
        }
    }

    UpdateMode(imu.t);
    global_state_ = global_filter_.State();
    local_state_ = local_filter_.State();
}

void PoseFusion::ProcessOdom(const OdomData& odom) {
    if (!inited_ || !std::isfinite(odom.t) || !std::isfinite(odom.vx) || !std::isfinite(odom.vw)) return;

    const bool gnss_raw_fresh = config_.use_gnss && gnss_guard_.HasRawFixFresh(odom.t, 2.0);
    odom_guard_.Update(odom.t, odom.vx, odom.vw, last_unbiased_gz_,
                       gnss_guard_.GetRawSpeed(odom.t), gnss_raw_fresh,
                       static_detector_.IsImuCalm(),
                       options_.odom_slip_vw_thresh, options_.odom_long_dv_thresh,
                       global_filter_.GetAcceVar());
    last_sensor_time_ = odom.t;

    if (!config_.use_odom || !odom_guard_.IsHealthy()) return;

    const double scale = odom_guard_.GetScale();
    const double slip_noise = odom_guard_.SlipNoiseScale(odom.t, last_unbiased_gz_, options_.odom_slip_vw_thresh);
    const bool allow_adapt = (slip_noise <= 1.05);

    if (odom_guard_.IsStalledSpin()) {
        // 持续顶死/湿滑空转：隔离全局层轮速；有新鲜 GNSS 时同步隔离局部层，避免打滑反杀真 RTK
        if (!gnss_raw_fresh) {
            local_filter_.ObserveWheelSpeed(odom, scale, slip_noise, false);
        }
    } else {
        if (yaw_locked_ || !config_.use_gnss) {
            global_filter_.ObserveWheelSpeed(odom, scale, slip_noise, allow_adapt);
        }
        local_filter_.ObserveWheelSpeed(odom, scale, slip_noise, allow_adapt);
    }

    UpdateMode(odom.t);
    global_state_ = global_filter_.State();
    local_state_ = local_filter_.State();
}

void PoseFusion::ProcessMag(const MagData& mag) {
    if (!config_.use_mag || !inited_ || !mag.mag.AllFinite() || mag.mag.Norm() < 1e-3) return;

    double roll = 0.0, pitch = 0.0, yaw = 0.0;
    global_filter_.GetR().ToRPY(roll, pitch, yaw);

    // 首个有效磁力计样本即刻建立参考并完成初始航向对齐（无 3s 等待）
    if (!mag_guard_.HasMag() && !yaw_locked_) {
        const Vec3 m_lvl = (SO3::RotY(pitch) * SO3::RotX(roll)) * mag.mag;
        const double mh = std::hypot(m_lvl.x, m_lvl.y);
        if (mh < 1e-4) return;
        const double init_yaw = WrapToPi(std::atan2(m_lvl.x, m_lvl.y));
        const double init_dip = std::atan2(m_lvl.z, mh);
        mag_guard_.Initialize(true, mag.mag.Norm(), init_dip);
        global_filter_.SnapYaw(init_yaw, 20.0 * kDeg2Rad);
        if ((mag.t - init_time_) < 1.0) {
            local_filter_.SnapYaw(init_yaw, 20.0 * kDeg2Rad);
        }
        yaw_locked_ = true;
        mag_init_seen_ = true;
        global_state_ = global_filter_.State();
        local_state_ = local_filter_.State();
        return;
    }

    Vec3 bias_out;
    double raw_hdg_out = 0.0;
    if (!mag_guard_.Process(mag.t, mag.mag, roll, pitch, yaw, gyro_accum_yaw_, bias_out, raw_hdg_out)) {
        return;
    }

    if (options_.suspend_mag_after_rtk_lock && gnss_guard_.GetHeadingCount() >= 2 &&
        has_gnss_fix_time_ && (mag.t - last_gnss_fix_time_) < 900.0) {
        return;
    }

    if (!mag_guard_.CanUpdateFilter(mag.t)) return;

    const double noise_override = (gnss_guard_.GetHeadingCount() >= 2)
                                      ? std::max(global_filter_.GetMagStd(), options_.mag_rtk_locked_noise)
                                      : -1.0;

    global_filter_.ObserveMag(mag.mag, bias_out, mag_guard_.GetYawOffset(), noise_override);
    mag_guard_.MarkFilterUpdated(mag.t);
    global_state_ = global_filter_.State();
}

void PoseFusion::ProcessGnss(const GnssData& gnss) {
    if (!config_.use_gnss || !inited_) return;

    const bool is_fixed = (gnss.status == GnssStatus::FIXED);
    const bool is_float = (gnss.status == GnssStatus::FLOAT);
    if (!is_fixed && !(is_float && options_.use_gnss_float)) return;

    const Vec3 eff_lever = config_.auto_calibrate_lever_arm ? lever_cal_.GetLeverArm() : config_.gnss_lever_arm;

    if (!geo_.HasOrigin()) {
        if (!is_fixed) return;
        geo_.SetOrigin(gnss.lat, gnss.lon, gnss.alt);
        enu_bias_ = global_filter_.GetPos() + global_filter_.GetR() * eff_lever;
    }

    Vec3 enu;
    if (!geo_.ToEnu(gnss.lat, gnss.lon, gnss.alt, enu)) return;
    const Vec3 z_ant = enu + enu_bias_;

    const Vec3 local_p = local_filter_.GetPos();
    double lr = 0.0, lp = 0.0, local_yaw = 0.0;
    local_filter_.GetR().ToRPY(lr, lp, local_yaw);
    double gr = 0.0, gp = 0.0, global_yaw = 0.0;
    global_filter_.GetR().ToRPY(gr, gp, global_yaw);

    const Vec3 body_pos_pre = z_ant - global_filter_.GetR() * eff_lever;
    if (is_fixed) {
        gnss_guard_.UpdateRawFixSpeed(gnss.t, body_pos_pre, config_.max_robot_speed);
    }
    const bool odom_fresh_healthy = config_.use_odom && odom_guard_.IsFreshAndHealthy(gnss.t, 1.0);
    const bool odom_recent_long_slip = odom_guard_.RecentlyLongSlipped(gnss.t, 2.5);

    const RtkConsistencyGuard::EvalResult rtk_eval = rtk_guard_.Evaluate(
        gnss.t, body_pos_pre, local_p, global_yaw, local_yaw, yaw_locked_,
        static_detector_.IsStatic(), is_float, odom_fresh_healthy,
        odom_guard_.GetScaleStd(), global_filter_.GetGnssXyStd(), global_filter_.GetYawStd(),
        options_, odom_recent_long_slip, gnss.has_vel, gnss.vel_enu.Head2());
    if (!rtk_eval.accept) {
        if (is_fixed && config_.auto_calibrate_lever_arm && lever_cal_.GetUpdates() < 6 &&
            yaw_locked_ && odom_fresh_healthy && odom_guard_.GetScaleStd() < 0.12 &&
            !odom_recent_long_slip && global_filter_.GetGnssXyStd() < 0.08 &&
            rtk_guard_.GetCusumNorm() < 0.25) {
            lever_cal_.Update(gnss.t, z_ant.Head2(), local_p.Head2(), global_yaw, local_yaw,
                              global_filter_.GetGnssXyStd());
        } else if (odom_recent_long_slip || !odom_fresh_healthy) {
            lever_cal_.ResetAnchor();
        }
        return;
    }

    // 可选原生接收机质量（GST 标准差 / HDOP）平滑降权
    double extra_ns = rtk_eval.extra_noise_scale;
    bool allow_adapt = rtk_eval.allow_adapt;
    bool allow_heading = rtk_eval.allow_heading;
    if (gnss.pos_std_xy > 0.0 && std::isfinite(gnss.pos_std_xy)) {
        const double base_std = is_float ? options_.gnss_float_pos_noise
                                         : std::max(0.03, global_filter_.GetGnssXyStd());
        extra_ns *= Clamp(gnss.pos_std_xy / base_std, 1.0, 20.0);
        if (!is_float && gnss.pos_std_xy > 0.50) {
            allow_adapt = false;
            allow_heading = false;
        }
    }
    if (gnss.hdop > 2.5 && std::isfinite(gnss.hdop)) {
        extra_ns *= Clamp(gnss.hdop / 2.5, 1.0, 5.0);
        if (gnss.hdop > 4.0) {
            allow_adapt = false;
            allow_heading = false;
        }
    }

    const bool accepted = global_filter_.ObserveGps(
        z_ant, gnss.t, eff_lever, is_float, gnss_guard_.GetObservedMaxSpeed(),
        extra_ns, allow_adapt, rtk_eval.max_pos_step, yaw_locked_);
    if (!accepted) {
        if (odom_recent_long_slip || !odom_fresh_healthy) lever_cal_.ResetAnchor();
        return;
    }

    last_sensor_time_ = gnss.t;

    if (is_fixed) {
        const Vec3 body_pos = z_ant - global_filter_.GetR() * eff_lever;
        double r = 0.0, p = 0.0, yaw = 0.0;
        global_filter_.GetR().ToRPY(r, p, yaw);

        if (rtk_eval.is_clean) {
            last_gnss_fix_time_ = gnss.t;
            has_gnss_fix_time_ = true;
        }

        if (allow_heading) {
            double rtk_heading = 0.0, rtk_hdg_std = 0.1;
            double seg_dist = 0.0, seg_odom_dist = 0.0, seg_mean_ovx = 0.0;
            const bool got_straight = gnss_guard_.OnAcceptedFix(
                gnss.t, body_pos, global_filter_.GetGnssXyStd(),
                config_.max_robot_speed, odom_guard_, yaw, !mag_init_seen_,
                rtk_heading, rtk_hdg_std, seg_dist, seg_odom_dist, seg_mean_ovx);

            if (seg_dist > 0.0 && std::fabs(seg_odom_dist) > 0.0 &&
                !odom_guard_.RecentlyLongSlipped(gnss.t, 3.0) &&
                !rtk_guard_.IsSlowDriftActive() &&
                rtk_guard_.GetCusumNorm() < 0.5 * options_.rtk_cusum_thresh) {
                odom_guard_.UpdateScale(seg_dist, seg_odom_dist, seg_mean_ovx,
                                        global_filter_.GetGnssXyStd());
            }

            double use_heading = rtk_heading;
            double use_std = rtk_hdg_std;
            bool have_heading = got_straight;
            if (odom_fresh_healthy) {
                traj_aligner_.PushSample(gnss.t, body_pos.Head2(), local_p.Head2());
                double traj_hdg = 0.0, traj_std = 0.1;
                if (traj_aligner_.TryAlign(local_yaw, traj_hdg, traj_std)) {
                    use_heading = traj_hdg;
                    use_std = traj_std;
                    have_heading = true;
                }
            }

            if (have_heading) {
                const bool was_unlocked = !yaw_locked_;
                const double yaw_diff = std::fabs(WrapToPi(use_heading - yaw));
                const bool need_snap = was_unlocked ||
                                       ((gnss_guard_.GetHeadingCount() == 0) &&
                                        (yaw_diff > 35.0 * kDeg2Rad) &&
                                        (global_filter_.GetYawStd() > 25.0 * kDeg2Rad));
                bool heading_used = false;
                if (need_snap) {
                    global_filter_.SnapYaw(use_heading, use_std);
                    if (was_unlocked) {
                        const Vec3 synced_p = z_ant - global_filter_.GetR() * eff_lever;
                        Vec3 synced_v = global_filter_.GetVel();
                        if (odom_fresh_healthy) {
                            synced_v = global_filter_.GetR() *
                                       (local_filter_.GetR().Inverse() * local_filter_.GetVel());
                        }
                        global_filter_.ResetPosVel(synced_p, synced_v);
                    }
                    heading_used = true;
                } else {
                    const double max_innov = (gnss_guard_.GetHeadingCount() == 0) ? kPi : 0.8;
                    heading_used = global_filter_.ObserveHeading(use_heading, use_std, max_innov, false);
                }

                if (heading_used) {
                    yaw_locked_ = true;
                    gnss_guard_.IncrementHeadingCount();
                    if (config_.use_mag) {
                        mag_guard_.AlignWithRtkHeading(gnss.t, use_heading);
                    }
                }
            }
        }

        double pr = 0.0, pp = 0.0, post_yaw = 0.0;
        global_filter_.GetR().ToRPY(pr, pp, post_yaw);
        rtk_guard_.OnAccepted(gnss.t, body_pos, local_p, post_yaw, local_yaw, yaw_locked_, rtk_eval.is_clean);

        if (config_.auto_calibrate_lever_arm && yaw_locked_ && odom_fresh_healthy &&
            odom_guard_.GetScaleStd() < 0.12 && !odom_recent_long_slip &&
            global_filter_.GetGnssXyStd() < 0.08 &&
            (rtk_eval.is_clean || lever_cal_.GetUpdates() < 5)) {
            lever_cal_.Update(gnss.t, z_ant.Head2(), local_p.Head2(), post_yaw, local_yaw,
                              global_filter_.GetGnssXyStd());
        } else if (odom_recent_long_slip || !odom_fresh_healthy) {
            lever_cal_.ResetAnchor();
        }
    }

    UpdateMode(gnss.t);
    global_state_ = global_filter_.State();
}

HealthStatus PoseFusion::Health() const {
    HealthStatus st;
    st.imu_ok = inited_;
    st.odom_ok = config_.use_odom && odom_guard_.IsFreshAndHealthy(last_sensor_time_, 0.5);
    st.mag_ok = config_.use_mag && mag_guard_.HasMag();
    st.mag_disturbed = mag_guard_.IsDisturbed(last_sensor_time_);
    st.gnss_ok = config_.use_gnss && gnss_guard_.IsFresh(last_sensor_time_, 2.0);
    st.is_static = static_detector_.IsStatic();
    st.yaw_locked = yaw_locked_;
    st.wheel_slipping = odom_guard_.IsSlippingAt(last_sensor_time_, last_unbiased_gz_, options_.odom_slip_vw_thresh);
    st.rtk_slow_drift = rtk_guard_.IsSlowDriftActive();
    st.rtk_cusum_norm = rtk_guard_.GetCusumNorm();
    st.odom_scale = odom_guard_.GetScale();
    st.est_lever_arm = config_.auto_calibrate_lever_arm ? lever_cal_.GetLeverArm() : config_.gnss_lever_arm;
    st.lever_arm_updates = lever_cal_.GetUpdates();
    st.est_imu_dt = global_filter_.GetEstImuDt();
    st.est_gyro_var = global_filter_.GetGyroVar();
    st.est_acce_var = global_filter_.GetAcceVar();
    st.est_gnss_xy_std = global_filter_.GetGnssXyStd();
    st.est_odom_vx_std = global_filter_.GetOdomVxStd();
    st.est_mag_std = global_filter_.GetMagStd();
    st.observed_max_speed = gnss_guard_.GetObservedMaxSpeed();
    st.rtk_heading_count = gnss_guard_.GetHeadingCount();
    st.mode = mode_;
    return st;
}

}  // namespace pose_fusion
