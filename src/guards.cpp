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
    lin_accel_x_ = 0.0;
    last_slip_time_ = -1e9;
    last_long_slip_time_ = -1e9;
    zero_fault_count_ = 0;
    imu_dv_accum_ = 0.0;
    rot_slip_scale_ = 1.0;
    long_slip_scale_ = 1.0;
    long_slip_until_ = -1e9;
    long_dv_streak_ = 0;
    stall_spin_count_ = 0;
    stall_spin_dur_ = 0.0;
    stalled_spin_ = false;
    vel_win_.clear();
    odom_scale_ = 1.0;
    scale_var_ = 0.40 * 0.40;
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
                       double slip_vw_thresh, double long_dv_thresh, double acce_var) {
    const double dt_odom = (has_odom_ && t > last_time_ && (t - last_time_) < 0.5)
                               ? (t - last_time_)
                               : 0.04;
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
    const double eff_vw_th = std::max(slip_vw_thresh,
                                      0.25 * std::max(std::fabs(vw), std::fabs(last_gyro_z)));
    if (healthy_ && vw_err > eff_vw_th) {
        last_slip_time_ = t;
        if (vw_err > 1.20 || (vw_err > 0.80 && std::fabs(last_gyro_z) < 0.15) ||
            (vw_err > 0.35 && std::fabs(last_gyro_z) < 0.10 && std::fabs(vx) > 0.15 &&
             gnss_fresh && recent_gnss_speed < 0.15)) {
            last_long_slip_time_ = t;
        }
        if (std::fabs(vx) < 0.06) {
            rot_slip_scale_ = 1.0;
        } else {
            rot_slip_scale_ = Clamp(1.5 + 5.0 * (vw_err - eff_vw_th), 1.5, 20.0);
        }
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
        const double dt_w = t - vel_win_.front().t;
        const double dv_odom = odom_scale_ * (vx - vel_win_.front().vx);
        const double dv_imu = imu_dv_accum_ - vel_win_.front().imu_dv;
        const double dv_err = std::fabs(dv_odom - dv_imu);
        // 由加速度计过程噪声与轮速尺度不确定度推导物理 Δv 标准差
        const double sigma_dv = std::sqrt(acce_var * acce_var * dt_w + 0.08 * 0.08 +
                                          std::pow(0.15 * GetScaleStd() * std::fabs(dv_odom), 2));
        const double eff_dv_th = std::max(long_dv_thresh, 3.5 * sigma_dv);
        const bool imu_matches_maneuver = (dv_odom * dv_imu > 0.0) &&
                                          (std::fabs(dv_imu) >= 0.7 * std::fabs(dv_odom));
        if (std::fabs(dv_odom) > 0.18 && dv_err > eff_dv_th && !imu_matches_maneuver) {
            ++long_dv_streak_;
            if (long_dv_streak_ >= 2) {
                long_slip_until_ = std::max(long_slip_until_, t + 1.5);
                last_slip_time_ = t;
                last_long_slip_time_ = t;
                const double s = Clamp(6.0 + 12.0 * (dv_err / eff_dv_th - 1.0), 6.0, 25.0);
                long_slip_scale_ = std::max(long_slip_scale_, s);
            }
        } else {
            long_dv_streak_ = 0;
        }
    }

    // 3) 持续顶死/湿滑草地纵向空转检测（结合 GNSS 真实地速，防止打滑轮速反杀真 RTK）
    const double abs_v_odom = std::fabs(odom_scale_ * vx);
    if (healthy_ && gnss_fresh && abs_v_odom > 0.20) {
        if (recent_gnss_speed < 0.35 * abs_v_odom && (abs_v_odom - recent_gnss_speed) > 0.30) {
            if (stall_spin_count_ < 100) ++stall_spin_count_;
            stall_spin_dur_ = std::min(5.0, stall_spin_dur_ + dt_odom);
            const double req_stall_dur = (recent_gnss_speed < 0.12) ? 0.70 : 1.05;
            if (stall_spin_dur_ >= req_stall_dur) {
                stalled_spin_ = true;
                long_slip_until_ = std::max(long_slip_until_, t + 2.0);
                last_slip_time_ = t;
                last_long_slip_time_ = t;
                long_slip_scale_ = 25.0;
            }
        } else if (recent_gnss_speed >= 0.60 * abs_v_odom) {
            stall_spin_count_ = 0;
            stall_spin_dur_ = 0.0;
            stalled_spin_ = false;
        }
    } else if (abs_v_odom < 0.12 || !gnss_fresh) {
        stall_spin_count_ = 0;
        stall_spin_dur_ = 0.0;
        stalled_spin_ = false;
    }

    if (t >= long_slip_until_ && !stalled_spin_) {
        long_slip_scale_ = 1.0;
    }

    if (has_odom_ && healthy_) {
        const double dt = t - last_time_;
        if (dt > 0.0 && dt < 0.5) seg_dist_ += last_vx_ * dt;
        if (dt > 0.005 && dt < 0.25 && !RecentlyLongSlipped(t, 1.0) && !stalled_spin_) {
            const double raw_ax = Clamp(odom_scale_ * (vx - last_vx_) / dt, -4.0, 4.0);
            lin_accel_x_ = 0.7 * lin_accel_x_ + 0.3 * raw_ax;
        } else if (dt >= 0.25 || stalled_spin_ || RecentlyLongSlipped(t, 1.0)) {
            lin_accel_x_ = 0.0;
        }
        seg_vx_sum_ += vx;
        ++seg_samples_;
    } else {
        lin_accel_x_ = 0.0;
    }

    last_time_ = t;
    last_vx_ = vx;
    last_vw_ = vw;
    has_odom_ = true;
}

void OdomGuard::UpdateScale(double dist_gnss_xy, double dist_odom_raw, double avg_odom_vx,
                            double gnss_xy_std) {
    if (!healthy_ || RecentlyLongSlipped(last_time_, 3.0) || stalled_spin_ ||
        std::fabs(avg_odom_vx) <= 0.08 || std::fabs(dist_odom_raw) <= 0.25) {
        return;
    }
    const double s_meas = Clamp(dist_gnss_xy / std::fabs(dist_odom_raw), 0.45, 2.2);
    const double eff_sg = std::max(0.03, gnss_xy_std);
    const double r_s = (2.0 * eff_sg * eff_sg) / (dist_odom_raw * dist_odom_raw) + 0.04 * 0.04;
    const double K = Clamp(scale_var_ / (scale_var_ + r_s), 0.04, 0.45);
    odom_scale_ = Clamp(odom_scale_ + K * (s_meas - odom_scale_), 0.5, 2.0);
    scale_var_ = std::max(0.025 * 0.025, (1.0 - K) * scale_var_);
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
    raw_speed_valid_ = false;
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
        raw_speed_valid_ = false;
    }
    const Vec2 xy = body_pos.Head2();
    raw_speed_win_.push_back(RawPosSample(t, xy));
    while (raw_speed_win_.size() > 2 && (t - raw_speed_win_.front().t) > 1.0) {
        raw_speed_win_.pop_front();
    }
    const double dt_w = t - raw_speed_win_.front().t;
    if (raw_speed_win_.size() >= 2 && dt_w >= 0.45) {
        const double spd = (xy - raw_speed_win_.front().xy).Norm() / dt_w;
        if (std::isfinite(spd) && spd <= max_robot_speed * 1.2) {
            raw_speed_ = raw_speed_valid_ ? (0.4 * raw_speed_ + 0.6 * spd) : spd;
            raw_speed_valid_ = true;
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
    last_clean_path_ = 0.0;
    last_clean_local_yaw_ = 0.0;
    last_clean_gnss_.SetZero();
    last_clean_local_.SetZero();
    last_clean_global_p_ = Vec2::Zero();
    rollback_count_ = 0;
    cum_path_len_ = 0.0;
    has_prev_local_ = false;
    prev_local_xy_ = Vec2::Zero();
    has_seen_fixed_ = false;
    last_seen_fixed_time_ = 0.0;
    has_streak_ = false;
    streak_anchor_time_ = 0.0;
    streak_anchor_path_ = 0.0;
    streak_anchor_gnss_ = Vec2::Zero();
    streak_anchor_local_ = Vec2::Zero();
    last_raw_time_ = 0.0;
    last_raw_gnss_ = Vec2::Zero();
    last_raw_local_ = Vec2::Zero();
    consistent_step_streak_ = 0;
    smooth_recovery_until_ = -1e9;
    anchors_.clear();
    cusum_vec_ = Vec2::Zero();
    pending_cusum_vec_ = Vec2::Zero();
    has_pending_cusum_ = false;
    slow_drift_active_ = false;
    rollback_done_this_episode_ = false;
    has_doppler_prev_ = false;
    last_doppler_t_ = 0.0;
    last_doppler_gnss_xy_ = Vec2::Zero();
    last_doppler_vel_xy_ = Vec2::Zero();
    doppler_cusum_ = Vec2::Zero();
}

void RtkConsistencyGuard::OnImuTurnGap() {
    anchors_.clear();
    has_clean_ = false;
    has_psi_ = false;
    has_streak_ = false;
    consistent_step_streak_ = 0;
}

double RtkConsistencyGuard::ComputeNormalizedSigma(const Vec2& r, const Vec2& dpl, double dL, double dt,
                                                   double gnss_xy_std, double odom_scale_std,
                                                   double yaw_std, double net_dyaw) {
    const double eff_sg = std::max(0.03, gnss_xy_std);
    const double v_bar = (dt > 0.05) ? std::min(5.0, dL / dt) : 0.0;
    const double sync_std = 0.08 * v_bar;  // 时间同步抖动噪声：静止为 0，运动时随速度线性增长
    const double D = dpl.Norm();
    const double eff_yaw_std = Clamp(yaw_std, 0.028, 0.25) + 0.0015 * std::sqrt(std::max(0.0, dt));
    const double loop_excess = std::max(0.0, dL - D);  // 往复折返路径中起止弦长抵消的航向/滑移耦合残余
    const double rot_chord = 2.0 * std::fabs(std::sin(0.5 * net_dyaw));
    const double rot_lev_std = 0.04 * rot_chord;  // 精确 SO(2) 旋转残余杆臂位置误差上界
    const double v_iso = 2.0 * eff_sg * eff_sg +
                         0.065 * 0.065 * dL +
                         (0.015 * dL) * (0.015 * dL) +
                         (0.022 * loop_excess) * (0.022 * loop_excess) +
                         (0.5 * eff_yaw_std * loop_excess) * (0.5 * eff_yaw_std * loop_excess) +
                         rot_lev_std * rot_lev_std +
                         0.004 * 0.004 * dt +
                         sync_std * sync_std +
                         0.035 * 0.035;
    if (D < 1e-4) {
        return r.Norm() / std::sqrt(v_iso);
    }
    const double invD = 1.0 / D;
    const double ux = dpl.x * invD, uy = dpl.y * invD;
    const double r_par = r.x * ux + r.y * uy;
    const double r_perp = -r.x * uy + r.y * ux;
    const double eff_scale_par = std::max(odom_scale_std, 0.035);
    const double v_par = v_iso + (eff_scale_par * D) * (eff_scale_par * D);
    const double v_perp = v_iso + (eff_yaw_std * D) * (eff_yaw_std * D);
    return std::sqrt((r_par * r_par) / v_par + (r_perp * r_perp) / v_perp);
}

void RtkConsistencyGuard::PushAnchor(double t, const Vec2& g_xy, const Vec2& l_xy,
                                     const Vec2& gp_xy, double cum_path, double local_yaw) {
    if (!anchors_.empty() && (t - anchors_.back().t) < 1.0) return;
    anchors_.push_back(Anchor(t, g_xy, l_xy, gp_xy, cum_path, local_yaw));
    if (anchors_.size() <= 20) return;

    // 零堆分配对数稀疏化：静止锚点保留至 240s，运动锚点限制在 60s / 40m 以内
    Anchor kept[24];
    int n_kept = 0;
    const int n = anchors_.size();
    kept[n_kept++] = anchors_[n - 1];
    for (int i = n - 2; i >= 0 && n_kept < 20; --i) {
        const double age = t - anchors_[i].t;
        const double dL_a = std::max(0.0, cum_path - anchors_[i].cum_path);
        if (age > 240.0) break;
        if (dL_a >= 0.10 && (age > 60.0 || dL_a > 40.0)) break;
        const double req_gap = std::max(1.0, 0.25 * age);
        if ((kept[n_kept - 1].t - anchors_[i].t) >= req_gap) {
            kept[n_kept++] = anchors_[i];
        }
    }
    anchors_.clear();
    for (int i = n_kept - 1; i >= 0; --i) {
        anchors_.push_back(kept[i]);
    }
}

RtkConsistencyGuard::EvalResult RtkConsistencyGuard::Evaluate(
    double t, const Vec3& gnss_body_pos, const Vec3& local_p,
    const Vec2& curr_global_p_xy,
    double global_yaw, double local_yaw, bool yaw_locked,
    bool is_static, bool is_float,
    bool odom_fresh_healthy, double odom_scale_std,
    double gnss_xy_std, double yaw_std_rad,
    const FilterOptions& options, bool odom_recently_long_slip,
    bool has_gnss_vel, const Vec2& gnss_vel_xy) {
    EvalResult res;
    if (!options.enable_rtk_consistency_guard) return res;

    const double fixed_gap = (!is_float && has_seen_fixed_) ? (t - last_seen_fixed_time_) : 0.0;
    const bool after_true_blackout = (!is_float && !slow_drift_active_ && has_seen_fixed_ && fixed_gap > 8.0);
    if (!is_float) {
        last_seen_fixed_time_ = t;
        has_seen_fixed_ = true;
    }

    const Vec2 g_xy = gnss_body_pos.Head2();
    const Vec2 l_xy = local_p.Head2();

    if (odom_fresh_healthy) {
        if (has_prev_local_) {
            const double dstep = (l_xy - prev_local_xy_).Norm();
            if (std::isfinite(dstep) && dstep < 5.0) cum_path_len_ += dstep;
        }
        prev_local_xy_ = l_xy;
        has_prev_local_ = true;
    }

    // 真实失锁（消息静默 > 8s）返回：仅在健康轮速计模式下启用平滑步长限幅（避免高速车载如 4.txt 隧道出口拖尾）
    if (after_true_blackout && !is_float && odom_fresh_healthy) {
        smooth_recovery_until_ = t + options.rtk_recovery_blend_sec;
        has_psi_ = yaw_locked;
        if (yaw_locked) psi_gl_ = WrapToPi(global_yaw - local_yaw);
        last_clean_time_ = t;
        last_clean_path_ = cum_path_len_;
        last_clean_local_yaw_ = local_yaw;
        last_clean_gnss_ = gnss_body_pos;
        last_clean_local_ = local_p;
        last_clean_global_p_ = curr_global_p_xy;
        anchors_.clear();
        anchors_.push_back(Anchor(t, g_xy, l_xy, curr_global_p_xy, cum_path_len_, local_yaw));
        cusum_vec_ = Vec2::Zero();
        pending_cusum_vec_ = Vec2::Zero();
        has_pending_cusum_ = false;
        slow_drift_active_ = false;
        rollback_done_this_episode_ = false;
        has_doppler_prev_ = false;
        doppler_cusum_ = Vec2::Zero();
        has_streak_ = false;
        consistent_step_streak_ = 0;

        res.accept = true;
        res.allow_heading = (yaw_std_rad > 0.15);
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

    if (odom_recently_long_slip) {
        anchors_.clear();
        has_clean_ = false;
        cusum_vec_ = Vec2::Zero();
        pending_cusum_vec_ = Vec2::Zero();
        has_pending_cusum_ = false;
        slow_drift_active_ = false;
        rollback_done_this_episode_ = false;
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

    const double eff_sg = std::max(0.03, gnss_xy_std);

    // 可选：GNSS 多普勒速度 vs 位置差分 CUSUM（无轮速计模式启用，避免与低频轮速计冲突）
    if (!odom_fresh_healthy && has_gnss_vel && gnss_vel_xy.AllFinite()) {
        if (has_doppler_prev_) {
            const double dt_d = t - last_doppler_t_;
            if (dt_d > 0.05 && dt_d < 30.0) {
                doppler_cusum_ *= std::exp(-dt_d / 90.0);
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

        const double doppler_th = std::max(0.30, 8.0 * eff_sg);
        if (!is_float && doppler_cusum_.Norm() > doppler_th) {
            slow_drift_active_ = true;
            res.accept = false;
            res.allow_heading = false;
            res.allow_adapt = false;
            res.is_clean = false;
            return res;
        }
    }

    if (!has_clean_ || !odom_fresh_healthy) return res;
    const bool can_rotate = (yaw_locked && has_psi_);
    if (!can_rotate && !is_static && !slow_drift_active_) return res;

    const double dt_clean = t - last_clean_time_;
    if (dt_clean <= 0.05) return res;

    const Vec2 dp_gnss = g_xy - last_clean_gnss_.Head2();
    const double dL_clean = std::max(0.0, cum_path_len_ - last_clean_path_);
    const double d_yaw_clean = std::fabs(WrapToPi(local_yaw - last_clean_local_yaw_));
    const Vec2 dp_loc_g = can_rotate ? RotateLocalToGlobal(l_xy - last_clean_local_.Head2()) : Vec2::Zero();
    const Vec2 offset_vec = dp_gnss - dp_loc_g;

    // 1) 统一 2x2 各向异性多尺度 GLR（天然统一覆盖短窗跳变、多径、静止 8mm/s 慢漂与 120~260s 长时漂移）
    const double eff_scale_std = slow_drift_active_ ? std::min(odom_scale_std, 0.06) : odom_scale_std;
    double z_glr = 0.0;
    if (can_rotate) {
        z_glr = ComputeNormalizedSigma(offset_vec, dp_loc_g, dL_clean, dt_clean,
                                       eff_sg, eff_scale_std, yaw_std_rad, d_yaw_clean);
    } else if (is_static && dL_clean < 0.05) {
        z_glr = ComputeNormalizedSigma(dp_gnss, Vec2::Zero(), dL_clean, dt_clean,
                                       eff_sg, eff_scale_std, yaw_std_rad, d_yaw_clean);
    } else if (!is_static) {
        const double d_loc_raw = (l_xy - last_clean_local_.Head2()).Norm();
        const Vec2 r_lb(std::fabs(dp_gnss.Norm() - d_loc_raw), 0.0);
        const Vec2 dpl_lb(d_loc_raw, 0.0);
        z_glr = ComputeNormalizedSigma(r_lb, dpl_lb, dL_clean, dt_clean,
                                       eff_sg, eff_scale_std, yaw_std_rad, d_yaw_clean);
    }
    for (int i = 0; i < anchors_.size(); ++i) {
        const Anchor& a = anchors_[i];
        const double dt_a = t - a.t;
        if (dt_a < 0.15 || dt_a > 240.0) continue;
        const double dL_a = std::max(0.0, cum_path_len_ - a.cum_path);
        const double d_yaw_a = std::fabs(WrapToPi(local_yaw - a.local_yaw));
        if (dL_a >= 0.10 && (dt_a > 45.0 || dL_a > 35.0)) continue;
        const Vec2 dpg_a = g_xy - a.gnss_xy;
        double z_a = 0.0;
        if (can_rotate) {
            const Vec2 dpl_a = RotateLocalToGlobal(l_xy - a.local_xy);
            z_a = ComputeNormalizedSigma(dpg_a - dpl_a, dpl_a, dL_a, dt_a,
                                         eff_sg, eff_scale_std, yaw_std_rad, d_yaw_a);
        } else if (is_static && dL_a < 0.05) {
            z_a = ComputeNormalizedSigma(dpg_a, Vec2::Zero(), dL_a, dt_a,
                                         eff_sg, eff_scale_std, yaw_std_rad, d_yaw_a);
        } else if (!is_static) {
            const double d_loc_a = (l_xy - a.local_xy).Norm();
            const Vec2 r_lb(std::fabs(dpg_a.Norm() - d_loc_a), 0.0);
            const Vec2 dpl_lb(d_loc_a, 0.0);
            z_a = ComputeNormalizedSigma(r_lb, dpl_lb, dL_a, dt_a,
                                         eff_sg, eff_scale_std, yaw_std_rad, d_yaw_a);
        }
        if (z_a > z_glr) z_glr = z_a;
    }

    // 2) 白化 2D 矢量 Page-CUSUM（静止或轮速尺度收敛后启用，按 GNSS 精度自适应缩放）
    double z_cusum = 0.0;
    Vec2 cusum_cand = Vec2::Zero();
    if ((odom_scale_std < 0.08 || is_static) && (can_rotate || (is_static && dL_clean < 0.05))) {
        cusum_cand = cusum_vec_;
        if (dt_clean > 0.05 && (dt_clean < 15.0 || slow_drift_active_)) {
            const double decay = std::exp(-dt_clean / std::max(10.0, options.rtk_cusum_tau_sec));
            cusum_cand = cusum_vec_ * decay + offset_vec;
            const double nrm = cusum_cand.Norm();
            double dist_allow = options.rtk_cusum_k_dist * dL_clean;
            if (nrm > 1e-6 && dL_clean > 1e-6) {
                const double inv_n = 1.0 / nrm;
                const double signed_par = (dp_loc_g.x * cusum_cand.x + dp_loc_g.y * cusum_cand.y) * inv_n;
                const double d_par = std::fabs(signed_par);
                const double d_perp = std::sqrt(std::max(0.0, dL_clean * dL_clean - d_par * d_par));
                const double k_par = (signed_par < 0.0 && d_perp < 0.35 * dL_clean)
                                         ? std::max(options.rtk_cusum_k_dist, 0.065)
                                         : options.rtk_cusum_k_dist;
                dist_allow = std::hypot(k_par * d_par, 0.012 * d_perp);
            }
            const double rot_allow = (dL_clean < 0.35 && d_yaw_clean > 0.06)
                                         ? (0.04 * std::min(d_yaw_clean, 1.5))
                                         : 0.0;
            const double allow = options.rtk_cusum_k_time * dt_clean + dist_allow + rot_allow;
            if (nrm <= allow) {
                cusum_cand = Vec2::Zero();
            } else {
                cusum_cand *= ((nrm - allow) / nrm);
            }
        }
        const double eff_cusum_th = std::max(options.rtk_cusum_thresh, 8.0 * eff_sg);
        z_cusum = options.rtk_glr_reject_sigma * (cusum_cand.Norm() / eff_cusum_th);
        pending_cusum_vec_ = cusum_cand;
        has_pending_cusum_ = true;
    } else {
        has_pending_cusum_ = false;
    }

    const double z_max = std::max(z_glr, z_cusum);
    if (z_max <= options.rtk_glr_soft_sigma) {
        slow_drift_active_ = false;
        rollback_done_this_episode_ = false;
        has_streak_ = false;
        consistent_step_streak_ = 0;
        return res;
    }

    has_pending_cusum_ = false;
    if (z_max > options.rtk_glr_reject_sigma) {
        slow_drift_active_ = true;
    }

    // 干净锚点回滚：仅在累积慢漂确诊时抹除检测延迟期间被 EKF 吸收的泄漏偏移（依托连续 local_filter_）
    if (!rollback_done_this_episode_ && slow_drift_active_ && can_rotate &&
        odom_fresh_healthy && !anchors_.empty() &&
        z_cusum >= 1.0 * options.rtk_glr_reject_sigma) {
        int best_idx = -1;
        double best_score = -1.0;
        for (int i = 0; i < anchors_.size(); ++i) {
            const Anchor& a = anchors_[i];
            const double age = t - a.t;
            if (age < 8.0 || age > 40.0) continue;
            const double dL_a = std::max(0.0, cum_path_len_ - a.cum_path);
            if (dL_a > 25.0) continue;
            if (is_static && dL_a >= 0.05) continue;
            const Vec2 dpg_a = g_xy - a.gnss_xy;
            const Vec2 dpl_a = RotateLocalToGlobal(l_xy - a.local_xy);
            const double d_yaw_a = std::fabs(WrapToPi(local_yaw - a.local_yaw));
            const double z_a = ComputeNormalizedSigma(dpg_a - dpl_a, dpl_a, dL_a, age,
                                                      eff_sg, eff_scale_std, yaw_std_rad, d_yaw_a);
            if (z_a >= options.rtk_glr_soft_sigma && z_a > best_score) {
                best_score = z_a;
                best_idx = i;
            }
        }
        if (best_idx >= 0) {
            const Anchor& ba = anchors_[best_idx];
            const Vec2 dpl_rb = RotateLocalToGlobal(l_xy - ba.local_xy);
            const Vec2 p_clean_now = ba.global_p_xy + dpl_rb;
            const Vec2 leak_vec = curr_global_p_xy - p_clean_now;
            const Vec2 drift_vec = (g_xy - ba.gnss_xy) - dpl_rb;
            const double leak_n = leak_vec.Norm();
            const double drift_n = drift_vec.Norm();
            const double cusum_n = cusum_cand.Norm();
            if (cusum_n > 1e-4 && leak_n >= 0.10 && leak_n <= 0.65 && drift_n > 0.25 &&
                (leak_vec.x * drift_vec.x + leak_vec.y * drift_vec.y) > 0.75 * leak_n * drift_n &&
                (leak_vec.x * cusum_cand.x + leak_vec.y * cusum_cand.y) > 0.75 * leak_n * cusum_n &&
                leak_n <= drift_n + 0.08) {
                res.has_rollback = true;
                res.rollback_pos_xy = p_clean_now;
                rollback_done_this_episode_ = true;
                ++rollback_count_;
            }
        }
    }

    if (!is_float) {
        const double dt_raw = has_streak_ ? (t - last_raw_time_) : 0.0;
        if (!has_streak_ || dt_raw <= 0.0 || dt_raw > 5.0) {
            has_streak_ = true;
            streak_anchor_time_ = t;
            streak_anchor_path_ = cum_path_len_;
            streak_anchor_gnss_ = g_xy;
            streak_anchor_local_ = l_xy;
            consistent_step_streak_ = 1;
        } else {
            const double rec_yaw_std = std::max(yaw_std_rad, 0.06 + 0.008 * std::sqrt(std::max(0.0, dt_clean)));
            const Vec2 dpl_step = can_rotate ? RotateLocalToGlobal(l_xy - last_raw_local_) : Vec2::Zero();
            const Vec2 step_vec = (g_xy - last_raw_gnss_) - dpl_step;
            const double z_step = ComputeNormalizedSigma(step_vec, dpl_step, dpl_step.Norm(), dt_raw,
                                                         eff_sg, odom_scale_std, rec_yaw_std);
            const Vec2 dpl_streak = can_rotate ? RotateLocalToGlobal(l_xy - streak_anchor_local_) : Vec2::Zero();
            const Vec2 streak_err_vec = (g_xy - streak_anchor_gnss_) - dpl_streak;
            const double dL_streak = std::max(0.0, cum_path_len_ - streak_anchor_path_);
            const double z_cum = ComputeNormalizedSigma(streak_err_vec, dpl_streak, dL_streak,
                                                        t - streak_anchor_time_,
                                                        eff_sg, odom_scale_std, rec_yaw_std);
            const double off_norm = offset_vec.Norm();
            const double drift_proj = (off_norm > 0.05)
                                          ? ((streak_err_vec.x * offset_vec.x + streak_err_vec.y * offset_vec.y) / off_norm)
                                          : 0.0;
            double drift_away_th = slow_drift_active_ ? std::max(0.032, 1.0 * eff_sg)
                                                      : std::max(0.04, 1.2 * eff_sg);
            if (!is_static && dL_streak >= 0.15 && off_norm > 0.05) {
                const double inv_off = 1.0 / off_norm;
                const double ux_o = offset_vec.x * inv_off, uy_o = offset_vec.y * inv_off;
                const double d_par_s = std::fabs(dpl_streak.x * ux_o + dpl_streak.y * uy_o);
                const double d_perp_s = std::sqrt(std::max(0.0, dL_streak * dL_streak - d_par_s * d_par_s));
                drift_away_th += std::hypot(0.040 * d_par_s, 0.015 * d_perp_s);
            }
            const bool still_drifting_away = (drift_proj > drift_away_th);
            if (z_step < 3.0 && z_cum < 2.8 && !still_drifting_away) {
                ++consistent_step_streak_;
            } else {
                streak_anchor_time_ = t;
                streak_anchor_path_ = cum_path_len_;
                streak_anchor_gnss_ = g_xy;
                streak_anchor_local_ = l_xy;
                consistent_step_streak_ = 1;
            }
        }
        last_raw_time_ = t;
        last_raw_gnss_ = g_xy;
        last_raw_local_ = l_xy;

        const double dL_streak_now = has_streak_ ? std::max(0.0, cum_path_len_ - streak_anchor_path_) : 0.0;
        const bool moving_fast_recovery =
            (!is_static && dL_streak_now >= 1.0 && dt_clean > 8.0 &&
             consistent_step_streak_ >= 8 && (t - streak_anchor_time_) >= 8.0);
        const bool slow_or_static_recovery =
            ((is_static || dL_streak_now < 1.0) && dt_clean > 15.0 &&
             consistent_step_streak_ >= 12 && (t - streak_anchor_time_) >= 12.0);
        const bool recovery_ready = moving_fast_recovery || slow_or_static_recovery;

        if (recovery_ready) {
            smooth_recovery_until_ = t + options.rtk_recovery_blend_sec;
            last_clean_time_ = t;
            last_clean_path_ = cum_path_len_;
            last_clean_local_yaw_ = local_yaw;
            last_clean_gnss_ = gnss_body_pos;
            last_clean_local_ = local_p;
            last_clean_global_p_ = curr_global_p_xy;
            anchors_.clear();
            anchors_.push_back(Anchor(t, g_xy, l_xy, curr_global_p_xy, cum_path_len_, local_yaw));
            cusum_vec_ = Vec2::Zero();
            pending_cusum_vec_ = Vec2::Zero();
            has_pending_cusum_ = false;
            slow_drift_active_ = false;
            rollback_done_this_episode_ = false;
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

    if (z_max > options.rtk_glr_reject_sigma || slow_drift_active_) {
        res.accept = false;
        res.allow_heading = false;
        res.allow_adapt = false;
        res.is_clean = false;
        return res;
    }

    const double ratio = z_max / std::max(0.5, options.rtk_glr_soft_sigma);
    res.accept = true;
    res.allow_heading = false;
    res.allow_adapt = false;
    res.is_clean = false;
    res.extra_noise_scale = Clamp(ratio * ratio * 4.0, 4.0, 16.0);
    return res;
}

void RtkConsistencyGuard::OnAccepted(double t, const Vec3& gnss_body_pos, const Vec3& local_p,
                                     const Vec2& global_p_xy,
                                     double global_yaw, double local_yaw, bool yaw_locked,
                                     bool is_clean) {
    if (!is_clean) return;

    if (has_pending_cusum_) {
        cusum_vec_ = pending_cusum_vec_;
        has_pending_cusum_ = false;
    }

    if (yaw_locked) {
        const double meas_psi = WrapToPi(global_yaw - local_yaw);
        const double psi_alpha = (anchors_.size() < 8 || std::fabs(WrapToPi(meas_psi - psi_gl_)) > 0.04)
                                     ? 0.25
                                     : 0.05;
        psi_gl_ = has_psi_ ? WrapToPi(psi_gl_ + psi_alpha * WrapToPi(meas_psi - psi_gl_)) : meas_psi;
        has_psi_ = true;
    }

    last_clean_time_ = t;
    last_clean_path_ = cum_path_len_;
    last_clean_local_yaw_ = local_yaw;
    last_clean_gnss_ = gnss_body_pos;
    last_clean_local_ = local_p;
    last_clean_global_p_ = global_p_xy;
    has_clean_ = true;

    PushAnchor(t, gnss_body_pos.Head2(), local_p.Head2(), global_p_xy, cum_path_len_, local_yaw);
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
    calm_dur_ = 0.0;
    is_static_ = false;
}

bool StaticDetector::Update(const Vec3& gyro_unbiased, const Vec3& acce_unbiased, double g_norm,
                            bool odom_fresh_healthy, double odom_vx, double odom_vw,
                            bool gnss_fresh, double gnss_speed, double lin_acce_norm,
                            double dt) {
    // 若提供世界系线性加速度 ||R*(a-ba)+g||，可避免水平匀加速因正交于重力导致模长几乎不变而误判静止
    const double acce_err = (lin_acce_norm >= 0.0) ? lin_acce_norm : std::fabs(acce_unbiased.Norm() - g_norm);
    const double eff_acce_th = (lin_acce_norm >= 0.0) ? std::max(acce_thresh_, 0.35) : acce_thresh_;
    const bool imu_calm = (gyro_unbiased.Norm() < gyro_thresh_) && (acce_err < eff_acce_th);
    if (imu_calm) {
        if (calm_count_ < 100) ++calm_count_;
        calm_dur_ = std::min(5.0, calm_dur_ + Clamp(dt, 0.002, 0.25));
    } else {
        calm_count_ = 0;
        calm_dur_ = 0.0;
    }

    const bool odom_static = !odom_fresh_healthy || (std::fabs(odom_vx) < 0.02 && std::fabs(odom_vw) < 0.03);
    const bool gnss_static = odom_fresh_healthy || !gnss_fresh || (gnss_speed < 0.08);
    is_static_ = (calm_count_ >= 3 && calm_dur_ >= 0.28) && odom_static && gnss_static;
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

void LeverArmCalibrator::Configure(const Vec3& init_lever, double wide_prior_std) {
    lever_ = init_lever;
    wide_prior_std_ = std::max(0.10, wide_prior_std);
    // 贝叶斯自适应先验：未测量(0,0)采用宽先验快速收敛；已给出非零标定值采用紧先验保护稳态精度
    const double init_std = (init_lever.Head2().Norm() < 1e-3) ? wide_prior_std_ : 0.025;
    P_ = Mat2::Identity() * (init_std * init_std);
    mismatch_streak_ = 0;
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

    Mat2 PHt = P_ * H.Transpose();
    Mat2 S = H * PHt + R_mat;
    Mat2 S_inv;
    if (!S.AllFinite() || !Invert2(S, S_inv, 1e-18)) {
        anchor_t_ = t;
        anchor_z_xy_ = z_ant_xy;
        anchor_local_xy_ = local_xy;
        anchor_gyaw_ = global_yaw;
        anchor_lyaw_ = local_yaw;
        return false;
    }

    double d2 = innov.x * (S_inv(0, 0) * innov.x + S_inv(0, 1) * innov.y) +
                innov.y * (S_inv(1, 0) * innov.x + S_inv(1, 1) * innov.y);
    // 贝叶斯先验失配自愈：若非零初值严重错误（连续 2 次转弯 >3σ 失配），自动放宽先验重新收敛
    if (std::isfinite(d2) && d2 > 9.0 && P_(0, 0) < 0.15 * 0.15) {
        ++mismatch_streak_;
        const int req_streak = (d2 > 25.0) ? 2 : 4;
        if (mismatch_streak_ >= req_streak) {
            P_ = Mat2::Identity() * (wide_prior_std_ * wide_prior_std_);
            mismatch_streak_ = 0;
            PHt = P_ * H.Transpose();
            S = H * PHt + R_mat;
            if (!S.AllFinite() || !Invert2(S, S_inv, 1e-18)) {
                anchor_t_ = t;
                anchor_z_xy_ = z_ant_xy;
                anchor_local_xy_ = local_xy;
                anchor_gyaw_ = global_yaw;
                anchor_lyaw_ = local_yaw;
                return false;
            }
            d2 = innov.x * (S_inv(0, 0) * innov.x + S_inv(0, 1) * innov.y) +
                 innov.y * (S_inv(1, 0) * innov.x + S_inv(1, 1) * innov.y);
        } else {
            anchor_t_ = t;
            anchor_z_xy_ = z_ant_xy;
            anchor_local_xy_ = local_xy;
            anchor_gyaw_ = global_yaw;
            anchor_lyaw_ = local_yaw;
            return false;
        }
    } else if (std::isfinite(d2) && d2 <= 9.0) {
        mismatch_streak_ = 0;
    }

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

// ===================== GnssDelayEstimator =====================

void GnssDelayEstimator::Configure(double init_delay_sec) {
    delay_ = Clamp(init_delay_sec, 0.0, 0.40);
    const double init_std = (std::fabs(init_delay_sec) < 1e-4) ? 0.015 : 0.025;
    var_ = init_std * init_std;
    mismatch_streak_ = 0;
}

void GnssDelayEstimator::Reset() {
    Configure(0.0);
}

void GnssDelayEstimator::UpdateFromAccel(const Vec2& v_gnss_raw, const Vec2& v_odom_mid,
                                         const Vec2& a_odom_w, double vel_std) {
    if (!a_odom_w.AllFinite() || !v_gnss_raw.AllFinite() || !v_odom_mid.AllFinite()) return;
    const double a2 = a_odom_w.SquaredNorm();
    if (a2 <= 0.25 * 0.25) return;

    // 开环无反馈加速度互相关估计：v_gnss(t) ≈ v_odom(t - td) ≈ v_odom(t) - a_odom * td
    const Vec2 dv = v_gnss_raw - v_odom_mid;
    const double td_meas = Clamp(-(dv.x * a_odom_w.x + dv.y * a_odom_w.y) / a2, -0.05, 0.40);
    const double eff_sv = std::max(0.06, vel_std);
    const double r_td = (2.0 * eff_sv * eff_sv) / a2 + 0.03 * 0.03;

    // 同号持续失配自愈：防止噪声单次拉偏，同时允许真实大延迟快速收敛
    if (td_meas - delay_ > 0.06 && var_ < 0.08 * 0.08) {
        ++mismatch_streak_;
        if (mismatch_streak_ >= 4) {
            var_ = 0.15 * 0.15;
            mismatch_streak_ = 0;
        } else {
            return;
        }
    } else if (std::fabs(td_meas - delay_) <= 0.06) {
        mismatch_streak_ = 0;
    }

    const double K = Clamp(var_ / (var_ + r_td), 0.02, 0.35);
    delay_ = Clamp(delay_ + K * (td_meas - delay_), 0.0, 0.35);
    var_ = std::max(0.01 * 0.01, (1.0 - K) * var_);
}

// ===================== OdomExtrinsicCalibrator =====================

void OdomExtrinsicCalibrator::Configure(const Vec3& init_odom_lever, double init_mount_yaw) {
    odom_lever_ = init_odom_lever;
    const double l_std = (init_odom_lever.Head2().Norm() < 1e-4) ? 0.02 : 0.03;
    var_lx_ = l_std * l_std;
    var_ly_ = l_std * l_std;
    lever_mis_x_ = 0;
    lever_mis_y_ = 0;
    lever_updates_ = 0;

    mount_yaw_ = Clamp(init_mount_yaw, -30.0 * kDeg2Rad, 30.0 * kDeg2Rad);
    const double y_std = (std::fabs(init_mount_yaw) < 1e-4) ? 0.02 : 0.03;
    var_yaw_ = y_std * y_std;
    yaw_mis_ = 0;
    yaw_mis_sign_ = 0;
    yaw_updates_ = 0;
}

void OdomExtrinsicCalibrator::Reset() {
    Configure(Vec3::Zero(), 0.0);
}

void OdomExtrinsicCalibrator::UpdateOdomLever(double omega_z, const Vec2& v_gnss_body_xy,
                                              double odom_vx_scaled, double vel_std) {
    if (!std::isfinite(omega_z) || std::fabs(omega_z) <= 0.30 || !v_gnss_body_xy.AllFinite()) return;
    if (lever_updates_ >= 60 && var_lx_ < 0.012 * 0.012 && var_ly_ < 0.012 * 0.012) return;

    const double r_l = std::pow(std::max(0.06, vel_std) / std::fabs(omega_z), 2) + 0.03 * 0.03;

    // vx_odom = v_gnss_x + omega_z * ly -> ly = (vx_odom - v_gnss_x) / omega_z (遵循 v_b = R^T v + w x l)
    // w x l = (-wz*ly, +wz*lx, 0) => v_b.x = v_g.x - wz*ly, v_b.y = v_g.y + wz*lx = 0
    // => lx = -v_g.y / wz, ly = (v_g.x - v_odom) / wz
    const double z_lx = Clamp(-v_gnss_body_xy.y / omega_z, -0.60, 0.60);
    const double z_ly = Clamp((v_gnss_body_xy.x - odom_vx_scaled) / omega_z, -0.60, 0.60);

    bool updated = false;
    // 更新 lx
    if (std::fabs(z_lx - odom_lever_.x) > 3.0 * std::sqrt(var_lx_ + r_l) && var_lx_ < 0.15 * 0.15) {
        if (++lever_mis_x_ >= 3) {
            var_lx_ = 0.25 * 0.25;
            lever_mis_x_ = 0;
        }
    } else {
        lever_mis_x_ = 0;
        const double Kx_raw = var_lx_ / (var_lx_ + r_l);
        const double Kx = Clamp(Kx_raw, 0.025, 0.35);
        odom_lever_.x = Clamp(odom_lever_.x + Kx * (z_lx - odom_lever_.x), -0.60, 0.60);
        var_lx_ = std::max(0.01 * 0.01, (1.0 - Kx_raw) * var_lx_);
        updated = true;
    }

    // 更新 ly
    if (std::fabs(z_ly - odom_lever_.y) > 3.0 * std::sqrt(var_ly_ + r_l) && var_ly_ < 0.15 * 0.15) {
        if (++lever_mis_y_ >= 3) {
            var_ly_ = 0.25 * 0.25;
            lever_mis_y_ = 0;
        }
    } else {
        lever_mis_y_ = 0;
        const double Ky_raw = var_ly_ / (var_ly_ + r_l);
        const double Ky = Clamp(Ky_raw, 0.025, 0.35);
        odom_lever_.y = Clamp(odom_lever_.y + Ky * (z_ly - odom_lever_.y), -0.60, 0.60);
        var_ly_ = std::max(0.01 * 0.01, (1.0 - Ky_raw) * var_ly_);
        updated = true;
    }
    if (updated) ++lever_updates_;
}

void OdomExtrinsicCalibrator::UpdateMountYaw(const Vec2& a_chassis_xy, const Vec2& a_imu_lvl_xy) {
    if (!a_chassis_xy.AllFinite() || !a_imu_lvl_xy.AllFinite()) return;
    if (yaw_updates_ >= 40 && var_yaw_ < 0.012 * 0.012) return;

    const double nc = a_chassis_xy.Norm();
    const double ni = a_imu_lvl_xy.Norm();
    if (nc <= 1.80 || ni <= 1.20 || std::fabs(nc - ni) >= 0.40 * nc) return;

    const double meas_dyaw = WrapToPi(std::atan2(a_chassis_xy.y, a_chassis_xy.x) -
                                      std::atan2(a_imu_lvl_xy.y, a_imu_lvl_xy.x));
    const double r_y = 0.18 * 0.18;
    // 同号持续失配自愈：连续 6 次同方向偏差 >4° 时放宽先验，支持大安装偏角在线纠偏
    if (std::fabs(meas_dyaw) > 4.0 * kDeg2Rad && var_yaw_ < 0.15 * 0.15) {
        const int sgn = (meas_dyaw > 0.0) ? 1 : -1;
        if (sgn == yaw_mis_sign_) {
            ++yaw_mis_;
        } else {
            yaw_mis_sign_ = sgn;
            yaw_mis_ = 1;
        }
        if (yaw_mis_ >= 6) {
            var_yaw_ = 0.35 * 0.35;
            yaw_mis_ = 0;
        }
    } else if (std::fabs(meas_dyaw) <= 4.0 * kDeg2Rad) {
        yaw_mis_ = 0;
        yaw_mis_sign_ = 0;
    }

    const double K = Clamp(var_yaw_ / (var_yaw_ + r_y), 0.02, 0.25);
    const double step = Clamp(K * meas_dyaw, -2.0 * kDeg2Rad, 2.0 * kDeg2Rad);
    mount_yaw_ = Clamp(mount_yaw_ + step, -30.0 * kDeg2Rad, 30.0 * kDeg2Rad);
    var_yaw_ = std::max(0.01 * 0.01, (1.0 - K) * var_yaw_);
    ++yaw_updates_;
}

// ===================== EkfGsfYaw =====================

void EkfGsfYaw::Reset() {
    const double yaw_step = 2.0 * kPi / static_cast<double>(kNumModels);
    const double init_yaw_var = std::pow(kPi / static_cast<double>(kNumModels), 2);
    for (int i = 0; i < kNumModels; ++i) {
        models_[i].vE = 0.0;
        models_[i].vN = 0.0;
        models_[i].yaw = WrapToPi((static_cast<double>(i) - 2.0) * yaw_step);
        models_[i].P.SetZero();
        models_[i].P(0, 0) = 1.0;
        models_[i].P(1, 1) = 1.0;
        models_[i].P(2, 2) = init_yaw_var;
        models_[i].w = 1.0 / static_cast<double>(kNumModels);
    }
    vel_updates_ = 0;
    accel_energy_ = 0.0;
}

void EkfGsfYaw::Predict(double dt, double ax_lvl, double ay_lvl, double gz_lvl,
                        double acce_var, double gyro_var) {
    if (!std::isfinite(dt) || dt <= 1e-6 || dt > 0.5) return;
    if (!std::isfinite(ax_lvl) || !std::isfinite(ay_lvl) || !std::isfinite(gz_lvl)) return;

    const double ah = std::hypot(ax_lvl, ay_lvl);
    if (ah > 0.25) {
        accel_energy_ += std::min(5.0, ah) * dt;
    }

    const double qa = acce_var * acce_var * dt;
    const double qg = gyro_var * gyro_var * dt;

    for (int m = 0; m < kNumModels; ++m) {
        Model& md = models_[m];
        const double cy = std::cos(md.yaw);
        const double sy = std::sin(md.yaw);
        const double aE = cy * ax_lvl - sy * ay_lvl;
        const double aN = sy * ax_lvl + cy * ay_lvl;

        md.vE += aE * dt;
        md.vN += aN * dt;
        md.yaw = WrapToPi(md.yaw + gz_lvl * dt);

        Mat3 F = Mat3::Identity();
        F(0, 2) = (-sy * ax_lvl - cy * ay_lvl) * dt;
        F(1, 2) = (cy * ax_lvl - sy * ay_lvl) * dt;

        Mat3 P_new = F * md.P * F.Transpose();
        P_new(0, 0) += qa;
        P_new(1, 1) += qa;
        P_new(2, 2) += qg;
        if (P_new.AllFinite()) md.P = P_new;
    }
}

void EkfGsfYaw::UpdateVel(double vE_meas, double vN_meas, double vel_std) {
    if (!std::isfinite(vE_meas) || !std::isfinite(vN_meas)) return;
    if (std::hypot(vE_meas, vN_meas) <= 0.25) return;

    const double r = std::pow(std::max(0.08, vel_std), 2);
    double logL[kNumModels];
    double max_logL = -1e18;

    for (int m = 0; m < kNumModels; ++m) {
        Model& md = models_[m];
        const double y0 = vE_meas - md.vE;
        const double y1 = vN_meas - md.vN;

        Mat2 S;
        S(0, 0) = md.P(0, 0) + r;
        S(0, 1) = md.P(0, 1);
        S(1, 0) = md.P(1, 0);
        S(1, 1) = md.P(1, 1) + r;
        const double det = S(0, 0) * S(1, 1) - S(0, 1) * S(1, 0);
        Mat2 S_inv;
        if (!S.AllFinite() || det <= 1e-12 || !Invert2(S, S_inv, 1e-12)) {
            logL[m] = -12.5;
            continue;
        }

        const double d2 = y0 * (S_inv(0, 0) * y0 + S_inv(0, 1) * y1) +
                          y1 * (S_inv(1, 0) * y0 + S_inv(1, 1) * y1);
        logL[m] = -0.5 * (std::min(d2, 25.0) + std::log(det));
        if (logL[m] > max_logL) max_logL = logL[m];

        // K = P[:, 0:2] * S_inv (3x2)
        double K[3][2];
        for (int i = 0; i < 3; ++i) {
            K[i][0] = md.P(i, 0) * S_inv(0, 0) + md.P(i, 1) * S_inv(1, 0);
            K[i][1] = md.P(i, 0) * S_inv(0, 1) + md.P(i, 1) * S_inv(1, 1);
        }

        md.vE += K[0][0] * y0 + K[0][1] * y1;
        md.vN += K[1][0] * y0 + K[1][1] * y1;
        md.yaw = WrapToPi(md.yaw + K[2][0] * y0 + K[2][1] * y1);

        // P = P - K * P[0:2, :] 对称化并加对角线下界
        Mat3 P_new = md.P;
        for (int i = 0; i < 3; ++i) {
            for (int j = 0; j < 3; ++j) {
                P_new(i, j) -= K[i][0] * md.P(0, j) + K[i][1] * md.P(1, j);
            }
        }
        for (int i = 0; i < 3; ++i) {
            if (P_new(i, i) < 1e-6) P_new(i, i) = 1e-6;
            for (int j = i + 1; j < 3; ++j) {
                const double avg = 0.5 * (P_new(i, j) + P_new(j, i));
                P_new(i, j) = avg;
                P_new(j, i) = avg;
            }
        }
        if (P_new.AllFinite()) md.P = P_new;
    }

    double w_sum = 0.0;
    for (int m = 0; m < kNumModels; ++m) {
        const double w = std::max(1e-6, models_[m].w * std::exp(logL[m] - max_logL));
        models_[m].w = w;
        w_sum += w;
    }
    if (w_sum > 1e-12) {
        const double inv = 1.0 / w_sum;
        for (int m = 0; m < kNumModels; ++m) models_[m].w *= inv;
    }
    ++vel_updates_;
}

bool EkfGsfYaw::GetYaw(double& yaw_out, double& yaw_std_out) const {
    double s_sin = 0.0, s_cos = 0.0;
    for (int m = 0; m < kNumModels; ++m) {
        s_sin += models_[m].w * std::sin(models_[m].yaw);
        s_cos += models_[m].w * std::cos(models_[m].yaw);
    }
    if (std::hypot(s_sin, s_cos) < 1e-6) return false;
    yaw_out = std::atan2(s_sin, s_cos);

    double var = 0.0;
    for (int m = 0; m < kNumModels; ++m) {
        const double dy = WrapToPi(models_[m].yaw - yaw_out);
        var += models_[m].w * (models_[m].P(2, 2) + dy * dy);
    }
    yaw_std_out = std::sqrt(std::max(1e-6, var));
    return true;
}

bool EkfGsfYaw::IsValid() const {
    if (vel_updates_ < 4 || accel_energy_ <= 0.6) return false;
    double max_w = 0.0;
    for (int m = 0; m < kNumModels; ++m) {
        if (models_[m].w > max_w) max_w = models_[m].w;
    }
    if (max_w <= 0.85) return false;
    double y = 0.0, ys = 1.0;
    return GetYaw(y, ys) && ys < 15.0 * kDeg2Rad;
}

}  // namespace pose_fusion
