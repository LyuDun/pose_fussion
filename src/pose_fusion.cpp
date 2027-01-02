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
    delay_cal_.Configure(config_.gnss_delay_sec);
    odom_ext_cal_.Configure(config_.odom_lever_arm, config_.imu_mount_yaw_rad);
    gsf_yaw_.Reset();
    state_hist_.clear();

    inited_ = false;
    yaw_locked_ = false;
    mag_init_seen_ = false;
    has_gnss_fix_time_ = false;
    has_prev_gsf_gnss_ = false;
    prev_gsf_t_ = 0.0;
    prev_gsf_body_xy_ = Vec2::Zero();
    gsf_diverge_streak_ = 0;
    has_prev_delay_gnss_ = false;
    prev_delay_t_ = 0.0;
    prev_delay_raw_body_xy_ = Vec2::Zero();
    prev_delay_odom_v_xy_ = Vec2::Zero();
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
    delay_cal_.Configure(config_.gnss_delay_sec);
    odom_ext_cal_.Configure(config_.odom_lever_arm, config_.imu_mount_yaw_rad);
    gsf_yaw_.Reset();
    state_hist_.clear();
    state_hist_.push_back(StateSnapshot(first_imu.t, global_filter_.GetPos(),
                                        global_filter_.GetVel(), global_filter_.GetR()));
    has_prev_gsf_gnss_ = false;
    prev_gsf_t_ = 0.0;
    prev_gsf_body_xy_ = Vec2::Zero();
    gsf_diverge_streak_ = 0;
    has_prev_delay_gnss_ = false;
    prev_delay_t_ = 0.0;
    prev_delay_raw_body_xy_ = Vec2::Zero();
    prev_delay_odom_v_xy_ = Vec2::Zero();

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

bool PoseFusion::LookupDelayedState(double t_query, Vec3& p_out, Vec3& v_out, SO3& R_out) const {
    const int n = state_hist_.size();
    if (n == 0) return false;
    if (t_query >= state_hist_.back().t) {
        const StateSnapshot& s = state_hist_.back();
        p_out = s.p;
        v_out = s.v;
        R_out = s.R;
        return true;
    }
    if (t_query <= state_hist_.front().t) {
        const StateSnapshot& s = state_hist_.front();
        p_out = s.p;
        v_out = s.v;
        R_out = s.R;
        return true;
    }
    for (int i = n - 1; i > 0; --i) {
        const StateSnapshot& s0 = state_hist_[i - 1];
        const StateSnapshot& s1 = state_hist_[i];
        if (t_query >= s0.t && t_query <= s1.t) {
            const double span = s1.t - s0.t;
            const double a = (span > 1e-9) ? Clamp((t_query - s0.t) / span, 0.0, 1.0) : 0.0;
            p_out = s0.p + (s1.p - s0.p) * a;
            v_out = s0.v + (s1.v - s0.v) * a;
            const double dot = s0.R.w * s1.R.w + s0.R.x * s1.R.x + s0.R.y * s1.R.y + s0.R.z * s1.R.z;
            const double sign = (dot < 0.0) ? -1.0 : 1.0;
            R_out = SO3((1.0 - a) * s0.R.w + a * sign * s1.R.w,
                        (1.0 - a) * s0.R.x + a * sign * s1.R.x,
                        (1.0 - a) * s0.R.y + a * sign * s1.R.y,
                        (1.0 - a) * s0.R.z + a * sign * s1.R.z).Normalized();
            return true;
        }
    }
    return false;
}

void PoseFusion::ProcessImu(const ImuData& imu) {
    if (!imu.gyro.AllFinite() || !imu.acce.AllFinite() || !std::isfinite(imu.t)) return;

    if (!inited_) {
        DynamicInit(imu);
        return;
    }

    const double eff_mount_yaw = config_.auto_calibrate_odom_extrinsic
                                     ? odom_ext_cal_.GetMountYaw()
                                     : config_.imu_mount_yaw_rad;
    ImuData imu_body = imu;
    if (std::fabs(eff_mount_yaw) > 1e-6) {
        const SO3 R_bm = SO3::RotZ(eff_mount_yaw);
        imu_body.gyro = R_bm * imu.gyro;
        imu_body.acce = R_bm * imu.acce;
    }

    const double dt = last_imu_valid_ ? (imu.t - last_imu_time_) : 0.0;
    if (last_imu_valid_ && dt > 1.5) {
        rtk_guard_.Reset();
        traj_aligner_.Reset();
    }
    const bool odom_pre_ok = config_.use_odom && odom_guard_.IsFreshAndHealthy(imu.t, 0.5) &&
                             !odom_guard_.IsSlippingAt(imu.t, last_unbiased_gz_, options_.odom_slip_vw_thresh);
    const double odom_ax = odom_pre_ok ? odom_guard_.GetLinAccelX() : 0.0;

    const bool pred_g = global_filter_.Predict(imu_body, odom_ax);
    const bool pred_l = local_filter_.Predict(imu_body, odom_ax);
    if (!pred_g && !pred_l) return;

    last_imu_time_ = imu.t;
    last_sensor_time_ = imu.t;
    last_imu_valid_ = true;

    const Vec3 gyro_unbiased = global_filter_.GetLastGyroUnbiased();
    const Vec3 acce_unbiased = imu_body.acce - global_filter_.GetBa();
    const double prev_gz = last_unbiased_gz_;
    last_unbiased_gz_ = gyro_unbiased.z;

    if (dt > 0.0 && dt < global_filter_.Options().max_imu_dt) {
        const double dyaw = ((dt > 0.20) ? (0.5 * (prev_gz + last_unbiased_gz_)) : last_unbiased_gz_) * dt;
        if (dt > 0.25 && std::fabs(dyaw) > 0.06) {
            traj_aligner_.Reset();
            rtk_guard_.OnImuTurnGap();
        }
        gyro_accum_yaw_ += dyaw;
        gnss_guard_.AddGyroDeltaYaw(dyaw);
        const Vec3 a_b_lin = acce_unbiased + local_filter_.GetR().Inverse() * local_filter_.GetGravity();
        odom_guard_.AccumulateImuAccelX(dt, a_b_lin.x);

        double gr = 0.0, gp = 0.0, gy = 0.0;
        global_filter_.GetR().ToRPY(gr, gp, gy);
        const Vec3 a_lvl = (SO3::RotY(gp) * SO3::RotX(gr)) * acce_unbiased;
        gsf_yaw_.Predict(dt, a_lvl.x, a_lvl.y, last_unbiased_gz_,
                         global_filter_.GetAcceVar(), global_filter_.GetGyroVar());

        if (config_.auto_calibrate_odom_extrinsic && odom_pre_ok &&
            !static_detector_.IsStatic() && !global_filter_.IsShocked()) {
            const Vec2 a_chassis_xy(odom_guard_.GetLinAccelX(),
                                    odom_guard_.GetScale() * odom_guard_.GetLastVx() * last_unbiased_gz_);
            odom_ext_cal_.UpdateMountYaw(a_chassis_xy, a_lvl.Head2());
        }
    }

    state_hist_.push_back(StateSnapshot(imu.t, global_filter_.GetPos(),
                                        global_filter_.GetVel(), global_filter_.GetR()));

    const bool odom_ok = config_.use_odom && odom_guard_.IsFreshAndHealthy(imu.t, 0.5);
    const bool gnss_ok = config_.use_gnss && gnss_guard_.IsFresh(imu.t, 2.0);
    const double lin_acce_norm = (global_filter_.GetR() * acce_unbiased + global_filter_.GetGravity()).Norm();
    const double static_dt = (dt > 0.0 && dt < 0.5) ? dt : global_filter_.GetEstImuDt();
    const bool is_static = static_detector_.Update(
        gyro_unbiased, acce_unbiased, global_filter_.GetGravity().Norm(),
        odom_ok, odom_guard_.GetLastVx(), odom_guard_.GetLastVw(),
        gnss_ok, gnss_guard_.GetRecentSpeed(), lin_acce_norm, static_dt);

    if (is_static) {
        if (config_.auto_calibrate_imu_noise && !global_filter_.IsShocked()) {
            double g_th = 0.0, a_th = 0.0, g_var = 0.0, a_var = 0.0;
            if (imu_noise_cal_.PushStaticSample(imu_body.gyro, imu_body.acce, global_filter_.GetEstImuDt(),
                                                g_th, a_th, g_var, a_var)) {
                static_detector_.UpdateThresholds(g_th, a_th);
                global_filter_.SetImuNoise(g_var, a_var);
                local_filter_.SetImuNoise(g_var, a_var);
            }
        }
        global_filter_.ObserveZeroVelocity();
        global_filter_.ObserveZeroAngularRate(imu_body.gyro);
        local_filter_.ObserveZeroVelocity();
        local_filter_.ObserveZeroAngularRate(imu_body.gyro);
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
    const bool gnss_speed_fresh = config_.use_gnss && gnss_guard_.HasRawSpeedFresh(odom.t, 2.0);
    odom_guard_.Update(odom.t, odom.vx, odom.vw, last_unbiased_gz_,
                       gnss_guard_.GetRawSpeed(odom.t), gnss_speed_fresh,
                       static_detector_.IsImuCalm(),
                       options_.odom_slip_vw_thresh, options_.odom_long_dv_thresh,
                       global_filter_.GetAcceVar());
    last_sensor_time_ = odom.t;

    if (!config_.use_odom || !odom_guard_.IsHealthy()) return;

    const double scale = odom_guard_.GetScale();
    const double slip_noise = odom_guard_.SlipNoiseScale(odom.t, last_unbiased_gz_, options_.odom_slip_vw_thresh);
    const bool allow_adapt = (slip_noise <= 1.05);
    const Vec3 eff_odom_lever = config_.auto_calibrate_odom_extrinsic
                                    ? odom_ext_cal_.GetOdomLever()
                                    : config_.odom_lever_arm;

    const bool gnss_accepted_fresh = config_.use_gnss && gnss_guard_.IsFresh(odom.t, 2.0);
    if (odom_guard_.IsStalledSpin()) {
        // 持续顶死/湿滑空转：隔离全局层轮速；有新鲜 GNSS 时同步隔离局部层，避免打滑反杀真 RTK
        if (!gnss_raw_fresh) {
            local_filter_.ObserveWheelSpeed(odom, scale, slip_noise, false, eff_odom_lever, false);
        }
    } else {
        if (yaw_locked_ || !config_.use_gnss || !gnss_accepted_fresh) {
            global_filter_.ObserveWheelSpeed(odom, scale, slip_noise, allow_adapt,
                                             eff_odom_lever, false);
        }
        local_filter_.ObserveWheelSpeed(odom, scale, slip_noise, allow_adapt,
                                        eff_odom_lever, false);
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

    // GNSS 延迟补偿：用历史状态环将 t - td 处的观测前推到当前滤波时刻
    const double eff_delay = config_.auto_calibrate_gnss_delay
                                 ? delay_cal_.GetDelay()
                                 : config_.gnss_delay_sec;
    Vec3 z_ant_eff = z_ant;
    const double t_meas = gnss.t - eff_delay;
    if (t_meas < global_filter_.State().t - 1e-4) {
        Vec3 p_del, v_del;
        SO3 R_del;
        if (LookupDelayedState(t_meas, p_del, v_del, R_del)) {
            z_ant_eff = z_ant + (global_filter_.GetPos() - p_del) +
                        (global_filter_.GetR() * eff_lever - R_del * eff_lever);
        }
    }

    const Vec3 local_p = local_filter_.GetPos();
    double lr = 0.0, lp = 0.0, local_yaw = 0.0;
    local_filter_.GetR().ToRPY(lr, lp, local_yaw);
    double gr = 0.0, gp = 0.0, global_yaw = 0.0;
    global_filter_.GetR().ToRPY(gr, gp, global_yaw);

    const Vec3 body_pos_pre = z_ant_eff - global_filter_.GetR() * eff_lever;
    if (is_fixed) {
        gnss_guard_.UpdateRawFixSpeed(gnss.t, body_pos_pre, config_.max_robot_speed);
    }
    const bool odom_fresh_healthy = config_.use_odom && odom_guard_.IsFreshAndHealthy(gnss.t, 1.0);
    const bool odom_recent_long_slip = odom_guard_.RecentlyLongSlipped(gnss.t, 2.5);

    const double eff_yaw_std = (gnss_guard_.GetHeadingCount() < 3)
                                   ? std::max(global_filter_.GetYawStd(), 0.20)
                                   : global_filter_.GetYawStd();
    const RtkConsistencyGuard::EvalResult rtk_eval = rtk_guard_.Evaluate(
        gnss.t, body_pos_pre, local_p, global_filter_.GetPos().Head2(),
        global_yaw, local_yaw, yaw_locked_,
        static_detector_.IsStatic(), is_float, odom_fresh_healthy,
        odom_guard_.GetScaleStd(), global_filter_.GetGnssXyStd(), eff_yaw_std,
        options_, odom_recent_long_slip, gnss.has_vel, gnss.vel_enu.Head2());
    if (!rtk_eval.accept) {
        bool state_changed = false;
        if (rtk_eval.has_rollback) {
            global_filter_.CorrectPosXY(rtk_eval.rollback_pos_xy);
            state_changed = true;
        }
        if (gnss.has_vel && gnss.vel_enu.AllFinite() &&
            gnss.vel_enu.Norm() < config_.max_robot_speed * 1.2 &&
            !odom_fresh_healthy && yaw_locked_ && !is_float) {
            if (global_filter_.ObserveGnssVel(gnss.vel_enu, eff_lever, false, gnss.vel_std,
                                              1.5, false, true)) {
                state_changed = true;
            }
        }
        if (is_fixed && config_.auto_calibrate_lever_arm && lever_cal_.GetUpdates() < 6 &&
            yaw_locked_ && odom_fresh_healthy && odom_guard_.GetScaleStd() < 0.12 &&
            !odom_recent_long_slip && global_filter_.GetGnssXyStd() < 0.08 &&
            rtk_guard_.GetCusumNorm() < 0.25) {
            lever_cal_.Update(gnss.t, z_ant_eff.Head2(), local_p.Head2(), global_yaw, local_yaw,
                              global_filter_.GetGnssXyStd());
        } else if (odom_recent_long_slip || !odom_fresh_healthy) {
            lever_cal_.ResetAnchor();
        }
        if (state_changed) {
            global_state_ = global_filter_.State();
        }
        return;
    }

    // 开环无反馈在线估计 GNSS 传输延迟（基于原始 z_ant 差分与轮速加速度互相关，杜绝闭环正反馈发散）
    if (is_fixed && rtk_eval.is_clean && yaw_locked_ && odom_fresh_healthy &&
        odom_guard_.GetScaleStd() < 0.08 && !odom_recent_long_slip &&
        !rtk_guard_.IsSlowDriftActive() && config_.auto_calibrate_gnss_delay) {
        const Vec2 raw_body_xy = (z_ant - global_filter_.GetR() * eff_lever).Head2();
        const Vec2 curr_odom_v_w = (global_filter_.GetR() *
                                    Vec3(odom_guard_.GetScale() * odom_guard_.GetLastVx(), 0.0, 0.0)).Head2();
        if (has_prev_delay_gnss_) {
            const double dt_d = gnss.t - prev_delay_t_;
            if (dt_d >= 0.25 && dt_d <= 1.5) {
                const Vec2 v_gnss_raw = (raw_body_xy - prev_delay_raw_body_xy_) * (1.0 / dt_d);
                const Vec2 v_odom_mid = (prev_delay_odom_v_xy_ + curr_odom_v_w) * 0.5;
                const Vec2 a_odom_w = (curr_odom_v_w - prev_delay_odom_v_xy_) * (1.0 / dt_d);
                delay_cal_.UpdateFromAccel(v_gnss_raw, v_odom_mid, a_odom_w,
                                           std::max(0.08, 2.0 * global_filter_.GetGnssXyStd() / dt_d));
            }
        }
        prev_delay_t_ = gnss.t;
        prev_delay_raw_body_xy_ = raw_body_xy;
        prev_delay_odom_v_xy_ = curr_odom_v_w;
        has_prev_delay_gnss_ = true;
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
        z_ant_eff, gnss.t, eff_lever, is_float, gnss_guard_.GetObservedMaxSpeed(),
        extra_ns, allow_adapt, rtk_eval.max_pos_step, yaw_locked_);
    if (!accepted) {
        if (odom_recent_long_slip || !odom_fresh_healthy) lever_cal_.ResetAnchor();
        return;
    }

    // 可选融合 GNSS 原生多普勒地速（未提供 has_vel 时自动跳过，完全向后兼容）
    if (gnss.has_vel && gnss.vel_enu.AllFinite() &&
        gnss.vel_enu.Norm() < config_.max_robot_speed * 1.2) {
        const bool odom_clean_vel =
            odom_fresh_healthy &&
            !odom_guard_.IsSlippingAt(gnss.t, last_unbiased_gz_, options_.odom_slip_vw_thresh);
        const double vel_ns = odom_clean_vel ? std::max(extra_ns, 3.0) : extra_ns;
        global_filter_.ObserveGnssVel(gnss.vel_enu, eff_lever, is_float,
                                      gnss.vel_std, vel_ns, allow_adapt, yaw_locked_);
    }

    last_sensor_time_ = gnss.t;

    if (is_fixed) {
        const Vec3 body_pos = z_ant_eff - global_filter_.GetR() * eff_lever;
        double r = 0.0, p = 0.0, yaw = 0.0;
        global_filter_.GetR().ToRPY(r, p, yaw);

        // 更新 EKFGSF_yaw 多假设航向滤波器（优先用多普勒速度，否则用位置差分）
        bool have_vel_for_gsf = false;
        Vec2 v_gsf_xy;
        double v_gsf_std = 0.15;
        if (gnss.has_vel && gnss.vel_enu.AllFinite() &&
            gnss.vel_enu.Norm() < config_.max_robot_speed * 1.2) {
            v_gsf_xy = gnss.vel_enu.Head2();
            v_gsf_std = (gnss.vel_std > 0.0) ? std::max(0.10, gnss.vel_std) : options_.gnss_vel_noise;
            have_vel_for_gsf = true;
            gsf_yaw_.UpdateVel(v_gsf_xy.x, v_gsf_xy.y,
                               (gnss.vel_std > 0.0) ? gnss.vel_std : options_.gnss_vel_noise);
        } else if (has_prev_gsf_gnss_ && rtk_eval.is_clean) {
            const double dt_g = gnss.t - prev_gsf_t_;
            if (dt_g >= 0.15 && dt_g <= 1.5) {
                v_gsf_xy = (body_pos.Head2() - prev_gsf_body_xy_) * (1.0 / dt_g);
                if (v_gsf_xy.Norm() < config_.max_robot_speed * 1.2) {
                    v_gsf_std = std::max(0.10, 2.0 * global_filter_.GetGnssXyStd() / dt_g);
                    have_vel_for_gsf = true;
                    gsf_yaw_.UpdateVel(v_gsf_xy.x, v_gsf_xy.y, v_gsf_std);
                }
            }
        }
        if (!rtk_eval.is_clean) {
            has_prev_gsf_gnss_ = false;
        } else if (!has_prev_gsf_gnss_ || (gnss.t - prev_gsf_t_) >= 0.15 || gnss.t < prev_gsf_t_) {
            prev_gsf_t_ = gnss.t;
            prev_gsf_body_xy_ = body_pos.Head2();
            has_prev_gsf_gnss_ = true;
        }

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

            if (!have_heading && !yaw_locked_ && gsf_yaw_.IsValid()) {
                double gsf_h = 0.0, gsf_s = 0.2;
                if (gsf_yaw_.GetYaw(gsf_h, gsf_s)) {
                    use_heading = gsf_h;
                    use_std = gsf_s;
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
                        const Vec3 synced_p = z_ant_eff - global_filter_.GetR() * eff_lever;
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

        // 任务初期航向辅助自愈（仅在尚未建立稳定 RTK 航向时介入，绝不劫持已收敛的主滤波器）
        if (yaw_locked_ && gnss_guard_.GetHeadingCount() < 2 && rtk_eval.is_clean && gsf_yaw_.IsValid()) {
            double gsf_h = 0.0, gsf_s = 1.0;
            if (gsf_yaw_.GetYaw(gsf_h, gsf_s) && gsf_s < 12.0 * kDeg2Rad &&
                std::fabs(WrapToPi(gsf_h - post_yaw)) > 45.0 * kDeg2Rad) {
                if (++gsf_diverge_streak_ >= 3) {
                    global_filter_.SnapYaw(gsf_h, gsf_s);
                    post_yaw = gsf_h;
                    gsf_diverge_streak_ = 0;
                }
            } else {
                gsf_diverge_streak_ = 0;
            }
        }

        rtk_guard_.OnAccepted(gnss.t, body_pos, local_p, global_filter_.GetPos().Head2(),
                              post_yaw, local_yaw, yaw_locked_, rtk_eval.is_clean);
        if (rtk_eval.is_clean && yaw_locked_ && !rtk_guard_.IsSlowDriftActive() &&
            rtk_guard_.GetCusumNorm() < 0.20) {
            local_filter_.BlendGyroBias(global_filter_.GetBg(), 0.05);
        }

        if (config_.auto_calibrate_odom_extrinsic && rtk_eval.is_clean && yaw_locked_ &&
            odom_fresh_healthy && odom_guard_.GetScaleStd() < 0.08 && !odom_recent_long_slip &&
            have_vel_for_gsf && std::fabs(last_unbiased_gz_) > 0.30 &&
            (!config_.auto_calibrate_lever_arm || lever_cal_.IsPriorTight())) {
            Vec3 v_body_w(v_gsf_xy.x, v_gsf_xy.y, 0.0);
            if (gnss.has_vel && gnss.vel_enu.AllFinite() &&
                gnss.vel_enu.Norm() < config_.max_robot_speed * 1.2) {
                v_body_w = gnss.vel_enu -
                           global_filter_.GetR() * global_filter_.GetLastGyroUnbiased().Cross(eff_lever);
            }
            const Vec3 v_b = global_filter_.GetR().Inverse() * v_body_w;
            odom_ext_cal_.UpdateOdomLever(last_unbiased_gz_, v_b.Head2(),
                                          odom_guard_.GetScale() * odom_guard_.GetLastVx(),
                                          std::max(0.22, v_gsf_std));
        }

        if (config_.auto_calibrate_lever_arm && yaw_locked_ && odom_fresh_healthy &&
            odom_guard_.GetScaleStd() < 0.12 && !odom_recent_long_slip &&
            global_filter_.GetGnssXyStd() < 0.08 &&
            (rtk_eval.is_clean || lever_cal_.GetUpdates() < 5)) {
            lever_cal_.Update(gnss.t, z_ant_eff.Head2(), local_p.Head2(), post_yaw, local_yaw,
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
    st.rtk_rollbacks = rtk_guard_.GetRollbackCount();
    st.odom_scale = odom_guard_.GetScale();
    st.est_lever_arm = config_.auto_calibrate_lever_arm ? lever_cal_.GetLeverArm() : config_.gnss_lever_arm;
    st.lever_arm_updates = lever_cal_.GetUpdates();
    st.est_odom_lever_arm = config_.auto_calibrate_odom_extrinsic
                                ? odom_ext_cal_.GetOdomLever()
                                : config_.odom_lever_arm;
    st.est_imu_mount_yaw = config_.auto_calibrate_odom_extrinsic
                               ? odom_ext_cal_.GetMountYaw()
                               : config_.imu_mount_yaw_rad;
    st.est_gnss_delay = config_.auto_calibrate_gnss_delay
                            ? delay_cal_.GetDelay()
                            : config_.gnss_delay_sec;
    st.gsf_yaw_valid = gsf_yaw_.IsValid();
    st.imu_shock = global_filter_.IsShocked();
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
