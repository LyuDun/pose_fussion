#include "pose_fusion/guards.hpp"

namespace pose_fusion {

// ===================== MagGuard =====================

void MagGuard::Configure(const FilterOptions& options) {
    options_ = options;
}

void MagGuard::Initialize(bool has_mag, double init_norm, double init_dip) {
    Reset();
    if (has_mag && std::isfinite(init_norm) && init_norm > 1e-3) {
        has_ref_ = true;
        ref_norm_ = init_norm;
        ref_dip_ = init_dip;
    }
}

void MagGuard::Reset() {
    has_ref_ = false;
    ref_norm_ = 0.0;
    ref_dip_ = 0.0;
    mag_minmax_inited_ = false;
    mag_min_x_ = mag_max_x_ = 0.0;
    mag_min_y_ = mag_max_y_ = 0.0;
    angle_bins_mask_ = 0;
    hard_iron_ready_ = false;
    hard_iron_bias_.SetZero();
    mag_yaw_offset_ = 0.0;
    has_raw_heading_ = false;
    last_raw_heading_ = 0.0;
    last_mag_time_ = 0.0;
    last_filter_update_time_ = -1e9;
    has_mag_time_ = false;
    disturbed_until_ = -1e9;
    clean_since_ = 0.0;
    clean_timer_inited_ = false;
    rate_window_.clear();
}

void MagGuard::UpdateHardIron(const Vec3& raw_mag, double est_yaw) {
    const double norm = raw_mag.Norm();
    if (has_ref_ && std::fabs(norm - ref_norm_) > 0.45 * ref_norm_) return;

    if (!mag_minmax_inited_) {
        mag_min_x_ = mag_max_x_ = raw_mag.x;
        mag_min_y_ = mag_max_y_ = raw_mag.y;
        mag_minmax_inited_ = true;
    } else {
        if (raw_mag.x < mag_min_x_) mag_min_x_ = raw_mag.x;
        if (raw_mag.x > mag_max_x_) mag_max_x_ = raw_mag.x;
        if (raw_mag.y < mag_min_y_) mag_min_y_ = raw_mag.y;
        if (raw_mag.y > mag_max_y_) mag_max_y_ = raw_mag.y;
    }

    int bin = static_cast<int>(WrapTo2Pi(est_yaw) / (kPi / 4.0));
    bin = std::max(0, std::min(7, bin));
    angle_bins_mask_ |= (1 << bin);

    int covered = 0;
    for (int i = 0; i < 8; ++i) {
        if (angle_bins_mask_ & (1 << i)) ++covered;
    }

    const double span_x = mag_max_x_ - mag_min_x_;
    const double span_y = mag_max_y_ - mag_min_y_;
    if (covered >= 6 && span_x > 1e-4 && span_y > 1e-4) {
        const double ratio = (span_x > span_y) ? (span_y / span_x) : (span_x / span_y);
        if (ratio > 0.65) {
            hard_iron_bias_.x = 0.5 * (mag_min_x_ + mag_max_x_);
            hard_iron_bias_.y = 0.5 * (mag_min_y_ + mag_max_y_);
            hard_iron_bias_.z = 0.0;
            hard_iron_ready_ = true;
        }
    }
}

bool MagGuard::Process(double t, const Vec3& raw_mag, double roll, double pitch, double est_yaw,
                       double gyro_accum_yaw, Vec3& bias_out, double& raw_heading_out) {
    if (!raw_mag.AllFinite() || raw_mag.Norm() < 1e-3) return false;

    if (has_mag_time_ && t < last_mag_time_ - 0.5) rate_window_.clear();
    last_mag_time_ = t;
    has_mag_time_ = true;

    if (!has_ref_) {
        const Vec3 m_lvl = (SO3::RotY(pitch) * SO3::RotX(roll)) * raw_mag;
        const double mh = std::hypot(m_lvl.x, m_lvl.y);
        if (mh < 1e-4) return false;
        has_ref_ = true;
        ref_norm_ = raw_mag.Norm();
        ref_dip_ = std::atan2(m_lvl.z, mh);
        clean_since_ = t;
        clean_timer_inited_ = true;
    }

    if (!IsDisturbed(t)) UpdateHardIron(raw_mag, est_yaw);

    bias_out = hard_iron_ready_ ? hard_iron_bias_ : Vec3::Zero();
    const Vec3 m_corr = raw_mag - bias_out;
    const double norm = m_corr.Norm();
    if (norm < 1e-3) return false;

    const Vec3 m_level = (SO3::RotY(pitch) * SO3::RotX(roll)) * m_corr;
    const double mh = std::hypot(m_level.x, m_level.y);
    if (mh < 1e-4) return false;

    const double dip = std::atan2(m_level.z, mh);
    const double raw_hdg = std::atan2(m_level.x, m_level.y);
    raw_heading_out = raw_hdg;
    last_raw_heading_ = raw_hdg;
    has_raw_heading_ = true;

    double ref_norm_eff = ref_norm_;
    if (hard_iron_ready_) {
        const double r_xy = 0.25 * ((mag_max_x_ - mag_min_x_) + (mag_max_y_ - mag_min_y_));
        ref_norm_eff = std::hypot(r_xy, m_corr.z);
    }

    const bool norm_bad = (ref_norm_eff > 1e-3) &&
                          (std::fabs(norm - ref_norm_eff) / ref_norm_eff > options_.mag_norm_rel_thresh);
    const bool dip_bad = (std::fabs(dip - ref_dip_) > options_.mag_dip_thresh_rad);

    bool rate_bad = false;
    rate_window_.push_back(HistSample(t, raw_hdg, gyro_accum_yaw));
    while (rate_window_.size() > 1 && (t - rate_window_.front().t) > 1.0) {
        rate_window_.pop_front();
    }
    if (rate_window_.size() >= 2 && (t - rate_window_.front().t) >= 0.35) {
        const HistSample& old = rate_window_.front();
        const double d_mag = WrapToPi(raw_hdg - old.mag_hdg);
        const double d_gyro = WrapToPi(gyro_accum_yaw - old.gyro_yaw);
        if (std::fabs(WrapToPi(d_mag - d_gyro)) > options_.mag_gyro_consistency_thresh_rad) {
            rate_bad = true;
        }
    }

    if (norm_bad || dip_bad || rate_bad) {
        disturbed_until_ = t + options_.mag_disturb_cooldown_sec;
        clean_timer_inited_ = false;
        return false;
    }

    if (IsDisturbed(t)) return false;

    if (!clean_timer_inited_) {
        clean_since_ = t;
        clean_timer_inited_ = true;
    } else if ((t - clean_since_) > 5.0) {
        ref_norm_ = 0.998 * ref_norm_ + 0.002 * norm;
        ref_dip_ = 0.998 * ref_dip_ + 0.002 * dip;
    }
    return true;
}

void MagGuard::AlignWithRtkHeading(double t, double rtk_heading_rad) {
    if (!has_raw_heading_ || IsDisturbed(t)) return;
    const double desired = WrapToPi(rtk_heading_rad - last_raw_heading_);
    mag_yaw_offset_ = WrapToPi(mag_yaw_offset_ + 0.15 * WrapToPi(desired - mag_yaw_offset_));
}

// ===================== OdomGuard =====================

void OdomGuard::Reset() {
    has_odom_ = false;
    healthy_ = true;
    last_time_ = 0.0;
    last_vx_ = 0.0;
    last_vw_ = 0.0;
    last_slip_time_ = -1e9;
    last_long_slip_time_ = -1e9;
    zero_fault_count_ = 0;
    imu_dv_accum_ = 0.0;
    rot_slip_scale_ = 1.0;
    long_slip_scale_ = 1.0;
    long_slip_until_ = -1e9;
    long_dv_streak_ = 0;
    stall_spin_count_ = 0;
    stalled_spin_ = false;
    vel_win_.clear();
    odom_scale_ = 1.0;
    scale_updates_ = 0;
    seg_dist_ = 0.0;
    seg_vx_sum_ = 0.0;
    seg_samples_ = 0;
}

void OdomGuard::AccumulateImuAccelX(double dt, double lin_ax_body) {
    if (dt > 0.0 && dt < 0.25 && std::isfinite(lin_ax_body)) {
        imu_dv_accum_ += lin_ax_body * dt;
    }
}

void OdomGuard::Update(double t, double vx, double vw, double last_gyro_z,
                       double recent_gnss_speed, bool gnss_fresh, bool imu_calm,
                       double slip_vw_thresh, double long_dv_thresh) {
    if (std::fabs(vx) < 0.005 && std::fabs(vw) < 0.005) {
        if (imu_calm && std::fabs(last_gyro_z) < 0.05) {
            zero_fault_count_ = 0;
        } else {
            const bool motion_evidence = (std::fabs(last_gyro_z) > 0.08) ||
                                         (!imu_calm && recent_gnss_speed > 0.15) ||
                                         (recent_gnss_speed > 0.60);
            if (motion_evidence) {
                if (zero_fault_count_ < 100) ++zero_fault_count_;
                if (zero_fault_count_ >= 30) healthy_ = false;
            }
        }
    } else if (std::fabs(vx) > 0.01 || std::fabs(vw) > 0.02) {
        zero_fault_count_ = 0;
        healthy_ = true;
    }

    // 1) 旋转打滑检测：轮速偏航角速度 vs 陀螺仪 Z 轴
    const double vw_err = std::fabs(vw - last_gyro_z);
    if (healthy_ && vw_err > slip_vw_thresh) {
        last_slip_time_ = t;
        rot_slip_scale_ = Clamp(3.0 + 15.0 * (vw_err - slip_vw_thresh), 3.0, 20.0);
    } else {
        rot_slip_scale_ = 1.0;
    }

    // 2) IMU-Odom 纵向瞬态空转/抱死检测（无需 GNSS 即可工作）
    if (!vel_win_.empty()) {
        const double bt = vel_win_.back().t;
        if (t < bt - 0.5 || (t - bt) > 1.0) {
            vel_win_.clear();
            long_dv_streak_ = 0;
        }
    }
    vel_win_.push_back(VelSample(t, vx, imu_dv_accum_));
    while (vel_win_.size() > 1 && (t - vel_win_.front().t) > 0.50) {
        vel_win_.pop_front();
    }
    if (healthy_ && vel_win_.size() >= 2 && (t - vel_win_.front().t) >= 0.25) {
        const double dv_odom = odom_scale_ * (vx - vel_win_.front().vx);
        const double dv_imu = imu_dv_accum_ - vel_win_.front().imu_dv;
        const double dv_err = std::fabs(dv_odom - dv_imu);
        if (dv_err > long_dv_thresh) {
            ++long_dv_streak_;
            if (long_dv_streak_ >= 2) {
                long_slip_until_ = std::max(long_slip_until_, t + 1.5);
                last_slip_time_ = t;
                last_long_slip_time_ = t;
                const double s = Clamp(6.0 + 12.0 * (dv_err / long_dv_thresh - 1.0), 6.0, 25.0);
                long_slip_scale_ = std::max(long_slip_scale_, s);
            }
        } else {
            long_dv_streak_ = 0;
        }
    }

    // 3) 持续顶死/湿滑草地纵向空转检测（结合 GNSS 真实地速，防止打滑轮速反杀真 RTK）
    const double abs_v_odom = std::fabs(odom_scale_ * vx);
    if (healthy_ && gnss_fresh && abs_v_odom > 0.20) {
        if (recent_gnss_speed < 0.30 * abs_v_odom && (abs_v_odom - recent_gnss_speed) > 0.25) {
            if (stall_spin_count_ < 100) ++stall_spin_count_;
            if (stall_spin_count_ >= 12) {
                stalled_spin_ = true;
                long_slip_until_ = std::max(long_slip_until_, t + 2.0);
                last_slip_time_ = t;
                last_long_slip_time_ = t;
                long_slip_scale_ = 25.0;
            }
        } else if (recent_gnss_speed >= 0.45 * abs_v_odom) {
            stall_spin_count_ = 0;
            stalled_spin_ = false;
        }
    } else if (abs_v_odom < 0.12 || !gnss_fresh) {
        stall_spin_count_ = 0;
        stalled_spin_ = false;
    }

    if (t >= long_slip_until_ && !stalled_spin_) {
        long_slip_scale_ = 1.0;
    }

    if (has_odom_ && healthy_) {
        const double dt = t - last_time_;
        if (dt > 0.0 && dt < 0.5) seg_dist_ += last_vx_ * dt;
        seg_vx_sum_ += vx;
        ++seg_samples_;
    }

    last_time_ = t;
    last_vx_ = vx;
    last_vw_ = vw;
    has_odom_ = true;
}

void OdomGuard::UpdateScale(double dist_gnss_xy, double dist_odom_raw, double avg_odom_vx) {
    if (!healthy_ || RecentlyLongSlipped(last_time_, 3.0) || stalled_spin_ ||
        std::fabs(avg_odom_vx) <= 0.08 || std::fabs(dist_odom_raw) <= 0.25) {
        return;
    }
    const double s_meas = Clamp(dist_gnss_xy / std::fabs(dist_odom_raw), 0.45, 2.2);
    const double gain = (scale_updates_ < 10) ? 0.25 : 0.06;
    odom_scale_ = Clamp(odom_scale_ + gain * (s_meas - odom_scale_), 0.5, 2.0);
    ++scale_updates_;
}

// ===================== GnssGuard =====================

void GnssGuard::Reset() {
    has_fix_ = false;
    last_fix_time_ = 0.0;
    last_body_pos_.SetZero();
    recent_speed_ = 0.0;
    observed_max_speed_ = 0.5;
    has_raw_fix_ = false;
    last_raw_fix_time_ = 0.0;
    raw_speed_ = 0.0;
    raw_speed_win_.clear();
    anchor_valid_ = false;
    anchor_time_ = 0.0;
    anchor_pos_.SetZero();
    accum_dyaw_ = 0.0;
    heading_count_ = 0;
}

void GnssGuard::UpdateRawFixSpeed(double t, const Vec3& body_pos, double max_robot_speed) {
    if (has_raw_fix_ && (t < last_raw_fix_time_ - 0.5 || (t - last_raw_fix_time_) > 5.0)) {
        raw_speed_win_.clear();
        raw_speed_ = 0.0;
    }
    const Vec2 xy = body_pos.Head2();
    raw_speed_win_.push_back(RawPosSample(t, xy));
    while (raw_speed_win_.size() > 2 && (t - raw_speed_win_.front().t) > 1.5) {
        raw_speed_win_.pop_front();
    }
    const double dt_w = t - raw_speed_win_.front().t;
    if (raw_speed_win_.size() >= 2 && dt_w >= 0.6) {
        const double spd = (xy - raw_speed_win_.front().xy).Norm() / dt_w;
        if (std::isfinite(spd) && spd <= max_robot_speed * 1.2) {
            raw_speed_ = has_raw_fix_ ? (0.5 * raw_speed_ + 0.5 * spd) : spd;
        }
    }
    last_raw_fix_time_ = t;
    has_raw_fix_ = true;
}

void GnssGuard::ResetAnchor(double t, const Vec3& pos, OdomGuard& odom_guard) {
    anchor_valid_ = true;
    anchor_time_ = t;
    anchor_pos_ = pos;
    accum_dyaw_ = 0.0;
    odom_guard.ResetSegment();
}

bool GnssGuard::OnAcceptedFix(double t, const Vec3& body_pos, double est_gnss_xy_std,
                              double max_robot_speed, OdomGuard& odom_guard,
                              double current_yaw, bool allow_blind_first_lock,
                              double& rtk_heading_out, double& heading_std_out,
                              double& seg_dist_out, double& seg_odom_dist_out, double& seg_mean_ovx_out) {
    seg_dist_out = 0.0;
    seg_odom_dist_out = 0.0;
    seg_mean_ovx_out = 0.0;

    if (has_fix_) {
        const double dt_prev = t - last_fix_time_;
        if (dt_prev > 0.05 && dt_prev < 5.0) {
            const double inst_spd = (body_pos - last_body_pos_).Head2().Norm() / dt_prev;
            if (inst_spd <= max_robot_speed * 1.2) {
                recent_speed_ = 0.6 * recent_speed_ + 0.4 * inst_spd;
                if (inst_spd > observed_max_speed_) {
                    observed_max_speed_ = std::min(max_robot_speed, 0.7 * observed_max_speed_ + 0.3 * inst_spd);
                }
            }
        } else if (dt_prev >= 5.0) {
            recent_speed_ = 0.0;
        }
    }
    last_body_pos_ = body_pos;
    last_fix_time_ = t;
    has_fix_ = true;

    if (!anchor_valid_) {
        ResetAnchor(t, body_pos, odom_guard);
        return false;
    }

    const double dt_seg = t - anchor_time_;
    if (dt_seg < 0.0 || dt_seg > 6.0 || std::fabs(accum_dyaw_) > 0.15) {
        ResetAnchor(t, body_pos, odom_guard);
        return false;
    }

    const Vec3 diff = body_pos - anchor_pos_;
    const double dist_xy = diff.Head2().Norm();
    const double min_dist = std::max(0.45, 4.0 * est_gnss_xy_std);

    if (dt_seg >= 0.5 && dist_xy >= min_dist) {
        const double avg_spd = dist_xy / dt_seg;
        bool valid_heading = false;

        if (avg_spd >= 0.10 && avg_spd <= max_robot_speed) {
            const double raw_cog = std::atan2(diff.y, diff.x);
            bool have_dir = false;
            int dir_sign = 1;

            const bool odom_ok = odom_guard.IsFreshAndHealthy(t, 1.0) && odom_guard.GetSegmentSamples() >= 4;
            if (odom_ok) {
                const double avg_ovx = odom_guard.GetSegmentMeanVx();
                if (std::fabs(avg_ovx) > 0.05) {
                    dir_sign = (avg_ovx >= 0.0) ? 1 : -1;
                    have_dir = true;
                }
            } else {
                if (allow_blind_first_lock && heading_count_ == 0) {
                    dir_sign = 1;
                    have_dir = true;
                } else if (std::cos(raw_cog - current_yaw) > 0.35) {
                    dir_sign = 1;
                    have_dir = true;
                }
            }

            if (have_dir) {
                rtk_heading_out = (dir_sign > 0) ? raw_cog : WrapToPi(raw_cog + kPi);
                heading_std_out = Clamp(std::max(0.06, est_gnss_xy_std) / dist_xy, 0.03, 0.20);
                if (odom_ok && std::fabs(accum_dyaw_) < 0.08) {
                    seg_dist_out = dist_xy;
                    seg_odom_dist_out = odom_guard.ConsumeSegmentDist();
                    seg_mean_ovx_out = odom_guard.GetSegmentMeanVx();
                }
                valid_heading = true;
            }
        }

        ResetAnchor(t, body_pos, odom_guard);
        return valid_heading;
    }
    return false;
}

// ===================== RtkConsistencyGuard =====================

void RtkConsistencyGuard::Reset() {
    has_clean_ = false;
    has_psi_ = false;
    psi_gl_ = 0.0;
    last_clean_time_ = 0.0;
    last_clean_gnss_.SetZero();
    last_clean_local_.SetZero();
    has_seen_gnss_ = false;
    last_seen_gnss_time_ = 0.0;
    has_streak_ = false;
    streak_anchor_time_ = 0.0;
    streak_anchor_gnss_ = Vec2::Zero();
    streak_anchor_local_ = Vec2::Zero();
    last_raw_time_ = 0.0;
    last_raw_gnss_ = Vec2::Zero();
    last_raw_local_ = Vec2::Zero();
    consistent_step_streak_ = 0;
    smooth_recovery_until_ = -1e9;
    clean_hist_.clear();
    slow_hist_.clear();
    has_static_anchor_ = false;
    static_anchor_gnss_ = Vec2::Zero();
    cusum_vec_ = Vec2::Zero();
    pending_cusum_vec_ = Vec2::Zero();
    has_pending_cusum_ = false;
    slow_drift_active_ = false;
    has_doppler_prev_ = false;
    last_doppler_t_ = 0.0;
    last_doppler_gnss_xy_ = Vec2::Zero();
    last_doppler_vel_xy_ = Vec2::Zero();
    doppler_cusum_ = Vec2::Zero();
}

RtkConsistencyGuard::EvalResult RtkConsistencyGuard::Evaluate(
    double t, const Vec3& gnss_body_pos, const Vec3& local_p,
    double global_yaw, double local_yaw, bool yaw_locked,
    bool is_static, bool is_float,
    bool odom_fresh_healthy, int odom_scale_updates,
    const FilterOptions& options, bool odom_recently_slipped,
    bool has_gnss_vel, const Vec2& gnss_vel_xy) {
    EvalResult res;
    if (!options.enable_rtk_consistency_guard) return res;

    const double gap = has_seen_gnss_ ? (t - last_seen_gnss_time_) : 0.0;
    const bool after_true_blackout = has_seen_gnss_ && (gap > 8.0);
    last_seen_gnss_time_ = t;
    has_seen_gnss_ = true;

    const Vec2 g_xy = gnss_body_pos.Head2();
    const Vec2 l_xy = local_p.Head2();

    // 真实失锁（消息静默 > 8s）返回：仅在健康轮速计模式下启用平滑步长限幅（避免高速车载如 4.txt 隧道出口拖尾）
    if (after_true_blackout && !is_float && odom_fresh_healthy) {
        smooth_recovery_until_ = t + options.rtk_recovery_blend_sec;
        has_psi_ = yaw_locked;
        if (yaw_locked) psi_gl_ = WrapToPi(global_yaw - local_yaw);
        last_clean_time_ = t;
        last_clean_gnss_ = gnss_body_pos;
        last_clean_local_ = local_p;
        clean_hist_.clear();
        clean_hist_.push_back(CleanSample(t, g_xy, l_xy));
        slow_hist_.clear();
        slow_hist_.push_back(CleanSample(t, g_xy, l_xy));
        has_static_anchor_ = false;
        cusum_vec_ = Vec2::Zero();
        pending_cusum_vec_ = Vec2::Zero();
        has_pending_cusum_ = false;
        slow_drift_active_ = false;
        has_doppler_prev_ = false;
        doppler_cusum_ = Vec2::Zero();
        has_streak_ = false;
        consistent_step_streak_ = 0;

        res.accept = true;
        res.allow_heading = false;
        res.allow_adapt = false;
        res.is_clean = false;
        res.max_pos_step = options.rtk_max_step_pos;
        return res;
    }

    if (t < smooth_recovery_until_) {
        res.max_pos_step = options.rtk_max_step_pos;
        res.allow_adapt = false;
        res.allow_heading = false;
        res.is_clean = false;
    }

    if (odom_recently_slipped) {
        clean_hist_.clear();
        slow_hist_.clear();
        has_clean_ = false;
        has_static_anchor_ = false;
        cusum_vec_ = Vec2::Zero();
        pending_cusum_vec_ = Vec2::Zero();
        has_pending_cusum_ = false;
        slow_drift_active_ = false;
        has_doppler_prev_ = false;
        doppler_cusum_ = Vec2::Zero();
        has_streak_ = false;
        consistent_step_streak_ = 0;
        res.accept = true;
        res.allow_heading = false;
        res.allow_adapt = false;
        res.is_clean = false;
        res.extra_noise_scale = 1.0;
        return res;
    }

    // 可选：GNSS 多普勒速度 vs 位置差分 CUSUM（即使完全无轮速计也能抓出假固定解超慢漂移；跨短时 FLOAT 保持衰减）
    if (has_gnss_vel && gnss_vel_xy.AllFinite()) {
        if (has_doppler_prev_) {
            const double dt_d = t - last_doppler_t_;
            if (dt_d > 0.05 && dt_d < 30.0) {
                const double decay = std::exp(-dt_d / 90.0);
                doppler_cusum_ *= decay;
                if (dt_d < 5.0) {
                    const Vec2 dp_g = g_xy - last_doppler_gnss_xy_;
                    const Vec2 dp_v = (last_doppler_vel_xy_ + gnss_vel_xy) * (0.5 * dt_d);
                    Vec2 err_d = dp_g - dp_v;
                    const double err_nrm = err_d.Norm();
                    const double dc_nrm = doppler_cusum_.Norm();
                    if (dc_nrm > 0.20 && err_nrm > 0.30 &&
                        (err_d.x * doppler_cusum_.x + err_d.y * doppler_cusum_.y) < 0.0) {
                        doppler_cusum_ = Vec2::Zero();
                        slow_drift_active_ = false;
                    } else {
                        if (err_nrm > 0.25) err_d *= (0.25 / err_nrm);
                        doppler_cusum_ += err_d;
                        const double nrm = doppler_cusum_.Norm();
                        const double allow = 0.004 * dt_d + 0.01 * dp_v.Norm();
                        if (nrm <= allow) {
                            doppler_cusum_ = Vec2::Zero();
                        } else {
                            doppler_cusum_ *= ((nrm - allow) / nrm);
                        }
                    }
                }
            } else if (dt_d <= 0.0 || dt_d >= 30.0) {
                doppler_cusum_ = Vec2::Zero();
            }
        }
        last_doppler_t_ = t;
        last_doppler_gnss_xy_ = g_xy;
        last_doppler_vel_xy_ = gnss_vel_xy;
        has_doppler_prev_ = true;

        if (!is_float && doppler_cusum_.Norm() > options.rtk_cusum_thresh) {
            slow_drift_active_ = true;
            res.accept = false;
            res.allow_heading = false;
            res.allow_adapt = false;
            res.is_clean = false;
            return res;
        }
    }

    if (!has_clean_) return res;

    // 静止非滚动锚点：彻底消除慢漂被滚动吸收进 last_clean_gnss_ 的“温水煮青蛙”漏洞
    if (is_static && odom_fresh_healthy) {
        if (!has_static_anchor_) {
            static_anchor_gnss_ = last_clean_gnss_.Head2();
            has_static_anchor_ = true;
        }
        if ((g_xy - static_anchor_gnss_).Norm() > options.rtk_static_drift_thresh) {
            slow_drift_active_ = true;
            res.accept = false;
            res.allow_heading = false;
            res.allow_adapt = false;
            res.is_clean = false;
            return res;
        }
    } else if (!is_static) {
        has_static_anchor_ = false;
    }

    if (!odom_fresh_healthy || !yaw_locked || !has_psi_) return res;

    const double dt_clean = t - last_clean_time_;
    if (dt_clean <= 0.05) return res;

    const Vec2 dp_gnss = g_xy - last_clean_gnss_.Head2();
    const Vec2 dp_loc_g = RotateLocalToGlobal(l_xy - last_clean_local_.Head2());
    const double d_loc = dp_loc_g.Norm();
    const Vec2 offset_vec = dp_gnss - dp_loc_g;
    const double err_short = offset_vec.Norm();
    const double base_scale_margin = (odom_scale_updates >= 5) ? 0.18 : ((odom_scale_updates >= 3) ? 0.35 : 0.55);
    const double scale_margin = slow_drift_active_ ? std::min(base_scale_margin, 0.18) : base_scale_margin;
    const double time_slack = slow_drift_active_ ? (0.012 * std::min(dt_clean, 12.0))
                                                 : (0.08 * std::min(dt_clean, 5.0));
    const double tol_short = std::max(0.20, scale_margin * d_loc + time_slack);

    double err_long = 0.0;
    double tol_long = 1e9;
    if (!clean_hist_.empty()) {
        const CleanSample& ref = clean_hist_.front();
        const double dt_long = t - ref.t;
        if (dt_long >= 1.5 && dt_long <= 30.0) {
            const Vec2 dpg_long = g_xy - ref.gnss_xy;
            const Vec2 dpl_long = RotateLocalToGlobal(l_xy - ref.local_xy);
            const double long_margin = (odom_scale_updates >= 5) ? 0.08 : ((odom_scale_updates >= 3) ? 0.35 : 0.55);
            err_long = (dpg_long - dpl_long).Norm();
            tol_long = std::max(0.20, long_margin * dpl_long.Norm() + 0.012 * dt_long);
        }
    }

    // 120s 慢时间尺度历史锚点 + 2D 矢量 Page-CUSUM（静止或轮速尺度收敛后启用，避免误拦未标定轮径）
    double slow_ratio = 0.0;
    double cusum_ratio = 0.0;
    if (odom_scale_updates >= 5 || is_static) {
        if (!slow_hist_.empty()) {
            const CleanSample& sref = slow_hist_.front();
            const double dt_slow = t - sref.t;
            if (dt_slow >= 30.0 && dt_slow <= 130.0) {
                const Vec2 dpg_slow = g_xy - sref.gnss_xy;
                const Vec2 dpl_slow = RotateLocalToGlobal(l_xy - sref.local_xy);
                const double tol_slow = std::max(0.35, 0.065 * dpl_slow.Norm() + 0.005 * dt_slow);
                slow_ratio = (dpg_slow - dpl_slow).Norm() / tol_slow;
            }
        }

        Vec2 cusum_cand = cusum_vec_;
        if (dt_clean > 0.05 && (dt_clean < 5.0 || slow_drift_active_)) {
            const double decay = std::exp(-dt_clean / std::max(10.0, options.rtk_cusum_tau_sec));
            cusum_cand = cusum_vec_ * decay + offset_vec;
            const double nrm = cusum_cand.Norm();
            const double allow = options.rtk_cusum_k_time * dt_clean + options.rtk_cusum_k_dist * d_loc;
            if (nrm <= allow) {
                cusum_cand = Vec2::Zero();
            } else {
                cusum_cand *= ((nrm - allow) / nrm);
            }
        }
        if (options.rtk_cusum_thresh > 1e-3) {
            cusum_ratio = cusum_cand.Norm() / options.rtk_cusum_thresh;
        }
        pending_cusum_vec_ = cusum_cand;
        has_pending_cusum_ = true;
    } else {
        has_pending_cusum_ = false;
    }

    const double worst_ratio = std::max(std::max(err_short / tol_short, err_long / tol_long),
                                        std::max(slow_ratio, cusum_ratio));
    if (worst_ratio <= 1.0) {
        slow_drift_active_ = false;
        has_streak_ = false;
        consistent_step_streak_ = 0;
        return res;
    }

    has_pending_cusum_ = false;
    if (cusum_ratio > 1.0 || slow_ratio > 1.0) {
        slow_drift_active_ = true;
    }

    if (!is_float) {
        const double dt_raw = has_streak_ ? (t - last_raw_time_) : 0.0;
        if (!has_streak_ || dt_raw <= 0.0 || dt_raw > 5.0) {
            has_streak_ = true;
            streak_anchor_time_ = t;
            streak_anchor_gnss_ = g_xy;
            streak_anchor_local_ = l_xy;
            consistent_step_streak_ = 1;
        } else {
            const double step_err = ((g_xy - last_raw_gnss_) - RotateLocalToGlobal(l_xy - last_raw_local_)).Norm();
            const Vec2 streak_err_vec = (g_xy - streak_anchor_gnss_) - RotateLocalToGlobal(l_xy - streak_anchor_local_);
            const double cum_err = streak_err_vec.Norm();
            const double off_norm = offset_vec.Norm();
            const double drift_proj = (off_norm > 0.05)
                                          ? ((streak_err_vec.x * offset_vec.x + streak_err_vec.y * offset_vec.y) / off_norm)
                                          : 0.0;
            const bool still_drifting_away = (drift_proj > 0.05);
            const double cum_tol = is_static ? 0.06 : std::max(0.20, 0.12 * (l_xy - streak_anchor_local_).Norm());
            if (step_err < 0.25 && cum_err <= cum_tol && !still_drifting_away) {
                ++consistent_step_streak_;
            } else {
                streak_anchor_time_ = t;
                streak_anchor_gnss_ = g_xy;
                streak_anchor_local_ = l_xy;
                consistent_step_streak_ = 1;
            }
        }
        last_raw_time_ = t;
        last_raw_gnss_ = g_xy;
        last_raw_local_ = l_xy;

        const bool recovery_ready =
            (!is_static && dt_clean > 10.0 && consistent_step_streak_ >= 8 && (t - streak_anchor_time_) >= 8.0) ||
            (is_static && dt_clean > 15.0 && consistent_step_streak_ >= 12 && (t - streak_anchor_time_) >= 12.0);

        if (recovery_ready) {
            smooth_recovery_until_ = t + options.rtk_recovery_blend_sec;
            last_clean_time_ = t;
            last_clean_gnss_ = gnss_body_pos;
            last_clean_local_ = local_p;
            clean_hist_.clear();
            clean_hist_.push_back(CleanSample(t, g_xy, l_xy));
            slow_hist_.clear();
            slow_hist_.push_back(CleanSample(t, g_xy, l_xy));
            has_static_anchor_ = false;
            cusum_vec_ = Vec2::Zero();
            pending_cusum_vec_ = Vec2::Zero();
            has_pending_cusum_ = false;
            slow_drift_active_ = false;
            doppler_cusum_ = Vec2::Zero();
            has_streak_ = false;
            consistent_step_streak_ = 0;

            res.accept = true;
            res.allow_heading = false;
            res.allow_adapt = false;
            res.is_clean = false;
            res.max_pos_step = options.rtk_max_step_pos;
            return res;
        }
    }

    if (worst_ratio > 1.35 || cusum_ratio > 1.0 || slow_ratio > 1.0 || slow_drift_active_) {
        res.accept = false;
        res.allow_heading = false;
        res.allow_adapt = false;
        res.is_clean = false;
        return res;
    }

    res.accept = true;
    res.allow_heading = false;
    res.allow_adapt = false;
    res.is_clean = false;
    res.extra_noise_scale = Clamp(worst_ratio * worst_ratio * 6.0, 6.0, 20.0);
    return res;
}

void RtkConsistencyGuard::OnAccepted(double t, const Vec3& gnss_body_pos, const Vec3& local_p,
                                     double global_yaw, double local_yaw, bool yaw_locked,
                                     bool is_clean) {
    if (!is_clean) return;

    if (has_pending_cusum_) {
        cusum_vec_ = pending_cusum_vec_;
        has_pending_cusum_ = false;
    }

    if (yaw_locked) {
        const double meas_psi = WrapToPi(global_yaw - local_yaw);
        psi_gl_ = has_psi_ ? WrapToPi(psi_gl_ + 0.05 * WrapToPi(meas_psi - psi_gl_)) : meas_psi;
        has_psi_ = true;
    }

    last_clean_time_ = t;
    last_clean_gnss_ = gnss_body_pos;
    last_clean_local_ = local_p;
    has_clean_ = true;

    const Vec2 g_xy = gnss_body_pos.Head2();
    const Vec2 l_xy = local_p.Head2();
    if (clean_hist_.empty() || (t - clean_hist_.back().t) >= 1.0) {
        clean_hist_.push_back(CleanSample(t, g_xy, l_xy));
    }
    while (clean_hist_.size() > 1 && (t - clean_hist_.front().t) > 25.0) {
        clean_hist_.pop_front();
    }

    if (slow_hist_.empty() || (t - slow_hist_.back().t) >= 4.0) {
        slow_hist_.push_back(CleanSample(t, g_xy, l_xy));
    }
    while (slow_hist_.size() > 1 && (t - slow_hist_.front().t) > 120.0) {
        slow_hist_.pop_front();
    }
}

// ===================== TrajectoryYawAligner =====================

void TrajectoryYawAligner::Reset() {
    buf_.clear();
}

void TrajectoryYawAligner::PushSample(double t, const Vec2& gnss_body_xy, const Vec2& local_xy) {
    if (!buf_.empty()) {
        const PairSample& back = buf_.back();
        if (t < back.t - 0.5 || (t - back.t) > 15.0) {
            buf_.clear();
        } else if ((local_xy - back.local_xy).Norm() < 0.08 && (t - back.t) < 0.5) {
            return;
        }
    }
    buf_.push_back(PairSample(t, gnss_body_xy, local_xy));
    while (buf_.size() > 30) buf_.pop_front();
}

bool TrajectoryYawAligner::TryAlign(double local_yaw, double& yaw_aligned_out, double& yaw_std_out) {
    if (buf_.size() < 4) return false;

    const double d_gnss = (buf_.back().gnss_xy - buf_.front().gnss_xy).Norm();
    const double d_local = (buf_.back().local_xy - buf_.front().local_xy).Norm();
    if (d_gnss < 0.45 || d_local < 0.35 || std::fabs(d_gnss / d_local - 1.0) >= 0.30) return false;

    Vec2 mean_g, mean_l;
    for (int i = 0; i < buf_.size(); ++i) {
        mean_g += buf_[i].gnss_xy;
        mean_l += buf_[i].local_xy;
    }
    const double inv_n = 1.0 / static_cast<double>(buf_.size());
    mean_g *= inv_n;
    mean_l *= inv_n;

    double re = 0.0, im = 0.0;
    for (int i = 0; i < buf_.size(); ++i) {
        const Vec2 l = buf_[i].local_xy - mean_l;
        const Vec2 g = buf_[i].gnss_xy - mean_g;
        re += l.x * g.x + l.y * g.y;
        im += l.x * g.y - l.y * g.x;
    }
    if (std::hypot(re, im) < 1e-6) return false;

    const double psi_gl = std::atan2(im, re);
    const double c = std::cos(psi_gl), s = std::sin(psi_gl);

    double sq_err = 0.0;
    for (int i = 0; i < buf_.size(); ++i) {
        const Vec2 l = buf_[i].local_xy - mean_l;
        const Vec2 g = buf_[i].gnss_xy - mean_g;
        const Vec2 l_rot(c * l.x - s * l.y, s * l.x + c * l.y);
        sq_err += (l_rot - g).SquaredNorm();
    }
    if (std::sqrt(sq_err * inv_n) >= std::max(0.08, 0.15 * d_gnss)) return false;

    yaw_aligned_out = WrapToPi(local_yaw + psi_gl);
    yaw_std_out = Clamp(0.05 / d_gnss, 0.025, 0.12);

    while (buf_.size() > 4) buf_.pop_front();
    return true;
}

// ===================== StaticDetector =====================

void StaticDetector::Configure(double gyro_thresh, double acce_thresh) {
    gyro_thresh_ = Clamp(gyro_thresh, 0.025, 0.08);
    acce_thresh_ = Clamp(acce_thresh, 0.20, 0.60);
    Reset();
}

void StaticDetector::UpdateThresholds(double gyro_thresh, double acce_thresh) {
    gyro_thresh_ = Clamp(gyro_thresh, 0.025, 0.08);
    acce_thresh_ = Clamp(acce_thresh, 0.20, 0.60);
}

void StaticDetector::Reset() {
    calm_count_ = 0;
    is_static_ = false;
}

bool StaticDetector::Update(const Vec3& gyro_unbiased, const Vec3& acce_unbiased, double g_norm,
                            bool odom_fresh_healthy, double odom_vx, double odom_vw,
                            bool gnss_fresh, double gnss_speed, double lin_acce_norm) {
    // 若提供世界系线性加速度 ||R*(a-ba)+g||，可避免水平匀加速因正交于重力导致模长几乎不变而误判静止
    const double acce_err = (lin_acce_norm >= 0.0) ? lin_acce_norm : std::fabs(acce_unbiased.Norm() - g_norm);
    const double eff_acce_th = (lin_acce_norm >= 0.0) ? std::max(acce_thresh_, 0.35) : acce_thresh_;
    const bool imu_calm = (gyro_unbiased.Norm() < gyro_thresh_) && (acce_err < eff_acce_th);
    if (imu_calm) {
        if (calm_count_ < 100) ++calm_count_;
    } else {
        calm_count_ = 0;
    }

    const bool odom_static = !odom_fresh_healthy || (std::fabs(odom_vx) < 0.02 && std::fabs(odom_vw) < 0.03);
    const bool gnss_static = odom_fresh_healthy || !gnss_fresh || (gnss_speed < 0.08);
    is_static_ = (calm_count_ >= 8) && odom_static && gnss_static;
    return is_static_;
}

// ===================== LeverArmCalibrator =====================

namespace {

inline Mat2 Rot2D(double yaw) {
    const double c = std::cos(yaw), s = std::sin(yaw);
    Mat2 R;
    R(0, 0) = c;
    R(0, 1) = -s;
    R(1, 0) = s;
    R(1, 1) = c;
    return R;
}

}  // namespace

void LeverArmCalibrator::Configure(const Vec3& init_lever, double prior_std) {
    lever_ = init_lever;
    const double ps = std::max(0.05, prior_std);
    P_ = Mat2::Identity() * (ps * ps);
    updates_ = 0;
    has_anchor_ = false;
}

void LeverArmCalibrator::ResetAnchor() {
    has_anchor_ = false;
}

bool LeverArmCalibrator::Update(double t, const Vec2& z_ant_xy, const Vec2& local_xy,
                                double global_yaw, double local_yaw, double gnss_xy_std) {
    // 已充分收敛则冻结，避免稳态噪声扰动
    if (updates_ >= 24 && P_(0, 0) < 0.012 * 0.012 && P_(1, 1) < 0.012 * 0.012) {
        return false;
    }

    if (!has_anchor_) {
        has_anchor_ = true;
        anchor_t_ = t;
        anchor_z_xy_ = z_ant_xy;
        anchor_local_xy_ = local_xy;
        anchor_gyaw_ = global_yaw;
        anchor_lyaw_ = local_yaw;
        return false;
    }

    const double dt = t - anchor_t_;
    const double dloc = (local_xy - anchor_local_xy_).Norm();
    const double dyaw = WrapToPi(global_yaw - anchor_gyaw_);
    if (dt < 0.0 || dt > 6.0 || dloc > 3.0) {
        anchor_t_ = t;
        anchor_z_xy_ = z_ant_xy;
        anchor_local_xy_ = local_xy;
        anchor_gyaw_ = global_yaw;
        anchor_lyaw_ = local_yaw;
        return false;
    }

    if (std::fabs(dyaw) < 30.0 * kDeg2Rad || dt < 0.4) {
        return false;
    }

    const double psi1 = WrapToPi(anchor_gyaw_ - anchor_lyaw_);
    const double psi2 = WrapToPi(global_yaw - local_yaw);
    const double psi = WrapToPi(psi1 + 0.5 * WrapToPi(psi2 - psi1));
    const Mat2 R_gl = Rot2D(psi);
    const Vec2 d_local = local_xy - anchor_local_xy_;
    const Vec2 dp_body(R_gl(0, 0) * d_local.x + R_gl(0, 1) * d_local.y,
                       R_gl(1, 0) * d_local.x + R_gl(1, 1) * d_local.y);
    const Vec2 y = (z_ant_xy - anchor_z_xy_) - dp_body;

    const Mat2 R1 = Rot2D(anchor_gyaw_);
    const Mat2 R2 = Rot2D(global_yaw);
    Mat2 H;
    for (int r = 0; r < 2; ++r) {
        for (int c = 0; c < 2; ++c) H(r, c) = R2(r, c) - R1(r, c);
    }

    const double r_std = std::max(0.04, gnss_xy_std) + 0.05 * dloc;
    const Mat2 R_mat = Mat2::Identity() * (r_std * r_std);
    const Vec2 innov(y.x - (H(0, 0) * lever_.x + H(0, 1) * lever_.y),
                     y.y - (H(1, 0) * lever_.x + H(1, 1) * lever_.y));

    const Mat2 PHt = P_ * H.Transpose();
    const Mat2 S = H * PHt + R_mat;
    Mat2 S_inv;
    if (!S.AllFinite() || !Invert2(S, S_inv, 1e-18)) {
        anchor_t_ = t;
        anchor_z_xy_ = z_ant_xy;
        anchor_local_xy_ = local_xy;
        anchor_gyaw_ = global_yaw;
        anchor_lyaw_ = local_yaw;
        return false;
    }

    const double d2 = innov.x * (S_inv(0, 0) * innov.x + S_inv(0, 1) * innov.y) +
                      innov.y * (S_inv(1, 0) * innov.x + S_inv(1, 1) * innov.y);
    if (!std::isfinite(d2) || d2 > 16.0) {
        anchor_t_ = t;
        anchor_z_xy_ = z_ant_xy;
        anchor_local_xy_ = local_xy;
        anchor_gyaw_ = global_yaw;
        anchor_lyaw_ = local_yaw;
        return false;
    }

    const Mat2 K = PHt * S_inv;
    double dlx = K(0, 0) * innov.x + K(0, 1) * innov.y;
    double dly = K(1, 0) * innov.x + K(1, 1) * innov.y;
    const double dnorm = std::hypot(dlx, dly);
    if (dnorm > 0.12) {
        const double sc = 0.12 / dnorm;
        dlx *= sc;
        dly *= sc;
    }

    lever_.x = Clamp(lever_.x + dlx, -1.5, 1.5);
    lever_.y = Clamp(lever_.y + dly, -1.5, 1.5);

    // Joseph 对称更新保证 P_ 正定
    const Mat2 I_KH = Mat2::Identity() - K * H;
    Mat2 P_new = I_KH * P_ * I_KH.Transpose() + K * R_mat * K.Transpose();
    const double off = 0.5 * (P_new(0, 1) + P_new(1, 0));
    P_new(0, 1) = off;
    P_new(1, 0) = off;
    if (P_new.AllFinite()) P_ = P_new;

    ++updates_;
    anchor_t_ = t;
    anchor_z_xy_ = z_ant_xy;
    anchor_local_xy_ = local_xy;
    anchor_gyaw_ = global_yaw;
    anchor_lyaw_ = local_yaw;
    return true;
}

// ===================== ImuNoiseCalibrator =====================

void ImuNoiseCalibrator::Reset() {
    ResetBlock();
    blocks_ = 0;
    est_gyro_std_ = 0.0;
    est_acce_std_ = 0.0;
}

void ImuNoiseCalibrator::ResetBlock() {
    count_ = 0;
    mean_g_.SetZero();
    m2_g_.SetZero();
    mean_a_.SetZero();
    m2_a_.SetZero();
}

bool ImuNoiseCalibrator::PushStaticSample(const Vec3& gyro, const Vec3& acce, double dt,
                                          double& gyro_thresh_out, double& acce_thresh_out,
                                          double& gyro_var_out, double& acce_var_out) {
    if (!gyro.AllFinite() || !acce.AllFinite()) return false;

    ++count_;
    const double inv_n = 1.0 / static_cast<double>(count_);
    const Vec3 dg1 = gyro - mean_g_;
    mean_g_ += dg1 * inv_n;
    const Vec3 dg2 = gyro - mean_g_;
    m2_g_.x += dg1.x * dg2.x;
    m2_g_.y += dg1.y * dg2.y;
    m2_g_.z += dg1.z * dg2.z;

    const Vec3 da1 = acce - mean_a_;
    mean_a_ += da1 * inv_n;
    const Vec3 da2 = acce - mean_a_;
    m2_a_.x += da1.x * da2.x;
    m2_a_.y += da1.y * da2.y;
    m2_a_.z += da1.z * da2.z;

    if (count_ < 40) return false;

    const double denom = static_cast<double>(count_ - 1);
    const double g_std = std::sqrt((m2_g_.x + m2_g_.y + m2_g_.z) / denom);
    const double a_std = std::sqrt((m2_a_.x + m2_a_.y + m2_a_.z) / denom);
    ResetBlock();

    if (!std::isfinite(g_std) || !std::isfinite(a_std) || g_std > 0.04 || a_std > 0.35) {
        return false;
    }

    const double alpha = (blocks_ < 3) ? 0.65 : 0.90;
    est_gyro_std_ = (blocks_ == 0) ? g_std : (alpha * est_gyro_std_ + (1.0 - alpha) * g_std);
    est_acce_std_ = (blocks_ == 0) ? a_std : (alpha * est_acce_std_ + (1.0 - alpha) * a_std);
    ++blocks_;

    gyro_thresh_out = Clamp(5.0 * est_gyro_std_, 0.025, 0.08);
    acce_thresh_out = Clamp(5.0 * est_acce_std_, 0.20, 0.60);
    const double eff_dt = Clamp(dt, 0.002, 0.1);
    gyro_var_out = Clamp(3.0 * est_gyro_std_ * std::sqrt(eff_dt), 0.015, 0.06);
    acce_var_out = Clamp(3.0 * est_acce_std_ * std::sqrt(eff_dt), 0.12, 0.40);
    return true;
}

}  // namespace pose_fusion
