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
    zero_fault_count_ = 0;
    odom_scale_ = 1.0;
    scale_updates_ = 0;
    seg_dist_ = 0.0;
    seg_vx_sum_ = 0.0;
    seg_samples_ = 0;
}

void OdomGuard::Update(double t, double vx, double vw, double last_gyro_z,
                       double recent_gnss_speed, bool imu_calm) {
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

    if (healthy_ && std::fabs(vw - last_gyro_z) > 0.12) {
        last_slip_time_ = t;
    }

    if (has_odom_ && healthy_) {
        const double dt = t - last_time_;
        if (dt > 0.0 && dt < 0.5) seg_dist_ += last_vx_ * dt;
    }
    if (healthy_) {
        seg_vx_sum_ += vx;
        ++seg_samples_;
    }

    last_time_ = t;
    last_vx_ = vx;
    last_vw_ = vw;
    has_odom_ = true;
}

void OdomGuard::UpdateScale(double dist_gnss_xy, double dist_odom_raw, double avg_odom_vx) {
    if (!healthy_ || std::fabs(avg_odom_vx) <= 0.08 || std::fabs(dist_odom_raw) <= 0.25) return;
    const double s_meas = Clamp(dist_gnss_xy / std::fabs(dist_odom_raw), 0.5, 2.0);
    const double gain = (scale_updates_ < 10) ? 0.25 : 0.06;
    odom_scale_ = Clamp(odom_scale_ + gain * (s_meas - odom_scale_), 0.6, 1.8);
    ++scale_updates_;
}

// ===================== GnssGuard =====================

void GnssGuard::Reset() {
    has_fix_ = false;
    last_fix_time_ = 0.0;
    last_body_pos_.SetZero();
    recent_speed_ = 0.0;
    observed_max_speed_ = 0.5;
    anchor_valid_ = false;
    anchor_time_ = 0.0;
    anchor_pos_.SetZero();
    accum_dyaw_ = 0.0;
    heading_count_ = 0;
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
}

RtkConsistencyGuard::EvalResult RtkConsistencyGuard::Evaluate(
    double t, const Vec3& gnss_body_pos, const Vec3& local_p,
    double global_yaw, double local_yaw, bool yaw_locked,
    bool is_static, bool is_float,
    bool odom_fresh_healthy, bool odom_scale_converged,
    const FilterOptions& options, bool odom_recently_slipped) {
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
        has_clean_ = false;
        has_streak_ = false;
        consistent_step_streak_ = 0;
        res.accept = true;
        res.allow_heading = false;
        res.allow_adapt = false;
        res.is_clean = false;
        res.extra_noise_scale = 1.0;
        return res;
    }

    if (!has_clean_) return res;

    if (is_static && odom_fresh_healthy) {
        if ((g_xy - last_clean_gnss_.Head2()).Norm() > options.rtk_static_drift_thresh) {
            res.accept = false;
            res.allow_heading = false;
            res.allow_adapt = false;
            res.is_clean = false;
            return res;
        }
    }

    if (!odom_fresh_healthy || !yaw_locked || !has_psi_) return res;

    const double dt_clean = t - last_clean_time_;
    if (dt_clean <= 0.05) return res;

    const Vec2 dp_gnss = g_xy - last_clean_gnss_.Head2();
    const Vec2 dp_loc_g = RotateLocalToGlobal(l_xy - last_clean_local_.Head2());
    const double d_loc = dp_loc_g.Norm();
    const double err_short = (dp_gnss - dp_loc_g).Norm();
    const double scale_margin = odom_scale_converged ? 0.18 : 0.35;
    const double tol_short = std::max(0.20, scale_margin * d_loc + 0.08 * std::min(dt_clean, 5.0));

    double err_long = 0.0;
    double tol_long = 1e9;
    if (!clean_hist_.empty()) {
        const CleanSample& ref = clean_hist_.front();
        const double dt_long = t - ref.t;
        if (dt_long >= 1.5 && dt_long <= 30.0) {
            const Vec2 dpg_long = g_xy - ref.gnss_xy;
            const Vec2 dpl_long = RotateLocalToGlobal(l_xy - ref.local_xy);
            const double long_margin = odom_scale_converged ? 0.08 : 0.35;
            err_long = (dpg_long - dpl_long).Norm();
            tol_long = std::max(0.20, long_margin * dpl_long.Norm() + 0.012 * dt_long);
        }
    }

    const double worst_ratio = std::max(err_short / tol_short, err_long / tol_long);
    if (worst_ratio <= 1.0) {
        has_streak_ = false;
        consistent_step_streak_ = 0;
        return res;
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
            const double cum_err = ((g_xy - streak_anchor_gnss_) - RotateLocalToGlobal(l_xy - streak_anchor_local_)).Norm();
            const double cum_tol = std::max(0.25, 0.15 * (l_xy - streak_anchor_local_).Norm());
            if (step_err < 0.25 && cum_err <= cum_tol) {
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
            (!is_static && dt_clean > 8.0 && consistent_step_streak_ >= 5 && (t - streak_anchor_time_) >= 3.0) ||
            (is_static && dt_clean > 15.0 && consistent_step_streak_ >= 10 && (t - streak_anchor_time_) >= 10.0);

        if (recovery_ready) {
            smooth_recovery_until_ = t + options.rtk_recovery_blend_sec;
            last_clean_time_ = t;
            last_clean_gnss_ = gnss_body_pos;
            last_clean_local_ = local_p;
            clean_hist_.clear();
            clean_hist_.push_back(CleanSample(t, g_xy, l_xy));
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

    if (worst_ratio > 1.35) {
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

}  // namespace pose_fusion
