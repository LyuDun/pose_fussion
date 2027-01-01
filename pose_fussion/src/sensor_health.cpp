#include "sensor_health.hpp"

#include <algorithm>
#include <cmath>

namespace pose_fusion {

// ===================== MagGuard =====================

void MagGuard::Configure(const RIEKF_Options& options) {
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
    hard_iron_bias_.setZero();
    mag_yaw_offset_ = 0.0;
    has_raw_heading_ = false;
    last_raw_heading_ = 0.0;
    last_mag_time_ = 0.0;
    has_mag_time_ = false;
    disturbed_until_ = -1e9;
    clean_since_ = 0.0;
    clean_timer_inited_ = false;
    rate_window_.clear();
}

void MagGuard::UpdateHardIron(const Vec3d& raw_mag, double est_yaw) {
    const double norm = raw_mag.norm();
    if (has_ref_ && std::fabs(norm - ref_norm_) > 0.45 * ref_norm_) {
        return;
    }

    if (!mag_minmax_inited_) {
        mag_min_x_ = mag_max_x_ = raw_mag.x();
        mag_min_y_ = mag_max_y_ = raw_mag.y();
        mag_minmax_inited_ = true;
    } else {
        if (raw_mag.x() < mag_min_x_) mag_min_x_ = raw_mag.x();
        if (raw_mag.x() > mag_max_x_) mag_max_x_ = raw_mag.x();
        if (raw_mag.y() < mag_min_y_) mag_min_y_ = raw_mag.y();
        if (raw_mag.y() > mag_max_y_) mag_max_y_ = raw_mag.y();
    }

    const double yaw_2pi = math::WrapTo2Pi(est_yaw);
    int bin = static_cast<int>(yaw_2pi / (M_PI / 4.0));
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
            hard_iron_bias_.x() = 0.5 * (mag_min_x_ + mag_max_x_);
            hard_iron_bias_.y() = 0.5 * (mag_min_y_ + mag_max_y_);
            hard_iron_bias_.z() = 0.0;
            hard_iron_ready_ = true;
        }
    }
}

bool MagGuard::Process(double t, const Vec3d& raw_mag, double roll, double pitch, double est_yaw,
                       double gyro_accum_yaw, Vec3d& bias_out, double& raw_heading_out) {
    if (!raw_mag.allFinite() || raw_mag.norm() < 1e-3) {
        return false;
    }

    if (has_mag_time_ && t < last_mag_time_ - 0.5) {
        rate_window_.clear();
    }
    last_mag_time_ = t;
    has_mag_time_ = true;

    // 若开机无有效磁基准，则用首帧建立基准
    if (!has_ref_) {
        const Vec3d m_lvl = (SO3::rotY(pitch) * SO3::rotX(roll)) * raw_mag;
        const double mh = std::hypot(m_lvl.x(), m_lvl.y());
        if (mh < 1e-4) return false;
        has_ref_ = true;
        ref_norm_ = raw_mag.norm();
        ref_dip_ = std::atan2(m_lvl.z(), mh);
        clean_since_ = t;
        clean_timer_inited_ = true;
    }

    // 仅在未处于干扰冷却时更新硬铁估计
    if (!IsDisturbed(t)) {
        UpdateHardIron(raw_mag, est_yaw);
    }

    bias_out = hard_iron_ready_ ? hard_iron_bias_ : Vec3d::Zero();
    const Vec3d m_corr = raw_mag - bias_out;
    const double norm = m_corr.norm();
    if (norm < 1e-3) {
        return false;
    }

    const Vec3d m_level = (SO3::rotY(pitch) * SO3::rotX(roll)) * m_corr;
    const double mh = std::hypot(m_level.x(), m_level.y());
    if (mh < 1e-4) {
        return false;
    }

    const double dip = std::atan2(m_level.z(), mh);
    const double raw_hdg = std::atan2(m_level.x(), m_level.y());
    raw_heading_out = raw_hdg;
    last_raw_heading_ = raw_hdg;
    has_raw_heading_ = true;

    // 参考模长（硬铁标定完成后同步调整水平半径基准）
    double ref_norm_eff = ref_norm_;
    if (hard_iron_ready_) {
        const double r_xy = 0.25 * ((mag_max_x_ - mag_min_x_) + (mag_max_y_ - mag_min_y_));
        ref_norm_eff = std::hypot(r_xy, m_corr.z());
    }

    // 第1层：模长相对偏差门控
    const double norm_rel_err = (ref_norm_eff > 1e-3) ? (std::fabs(norm - ref_norm_eff) / ref_norm_eff) : 0.0;
    const bool norm_bad = (norm_rel_err > options_.mag_norm_rel_thresh_);

    // 第2层：磁倾角偏差门控
    const bool dip_bad = (std::fabs(dip - ref_dip_) > options_.mag_dip_thresh_rad_);

    // 第3层：滑窗陀螺-磁力计变化率一致性检测
    bool rate_bad = false;
    rate_window_.push_back(HistSample{t, raw_hdg, gyro_accum_yaw});
    while (rate_window_.size() > 1 && (t - rate_window_.front().t) > 1.0) {
        rate_window_.pop_front();
    }
    if (rate_window_.size() >= 2 && (t - rate_window_.front().t) >= 0.35) {
        const HistSample& old = rate_window_.front();
        const double d_mag = math::WrapToPi(raw_hdg - old.mag_hdg);
        const double d_gyro = math::WrapToPi(gyro_accum_yaw - old.gyro_yaw);
        const double rate_err = std::fabs(math::WrapToPi(d_mag - d_gyro));
        if (rate_err > options_.mag_gyro_consistency_thresh_rad_) {
            rate_bad = true;
        }
    }

    if (norm_bad || dip_bad || rate_bad) {
        disturbed_until_ = t + options_.mag_disturb_cooldown_sec_;
        clean_timer_inited_ = false;
        return false;
    }

    if (IsDisturbed(t)) {
        return false;
    }

    if (!clean_timer_inited_) {
        clean_since_ = t;
        clean_timer_inited_ = true;
    } else if ((t - clean_since_) > 5.0) {
        // 长期处于干净磁场后缓慢跟踪基准（若开机在铁门附近也能逐步恢复）
        ref_norm_ = 0.998 * ref_norm_ + 0.002 * norm;
        ref_dip_ = 0.998 * ref_dip_ + 0.002 * dip;
    }

    return true;
}

void MagGuard::AlignWithRtkHeading(double t, double rtk_heading_rad) {
    if (!has_raw_heading_ || IsDisturbed(t)) {
        return;
    }
    const double desired = math::WrapToPi(rtk_heading_rad - last_raw_heading_);
    const double err = math::WrapToPi(desired - mag_yaw_offset_);
    mag_yaw_offset_ = math::WrapToPi(mag_yaw_offset_ + 0.15 * err);
}

// ===================== OdomGuard =====================

void OdomGuard::Reset() {
    has_odom_ = false;
    healthy_ = true;
    last_time_ = 0.0;
    last_vx_ = 0.0;
    last_vw_ = 0.0;
    zero_fault_count_ = 0;
    odom_scale_ = 1.0;
    scale_updates_ = 0;
    seg_dist_ = 0.0;
    seg_vx_sum_ = 0.0;
    seg_samples_ = 0;
}

void OdomGuard::Update(double t, double vx, double vw, double last_gyro_z, double recent_gnss_speed) {
    // 掉线/卡死全 0 故障检测（如 6-25-2.txt 在 t=2147s 后）
    if (std::fabs(vx) < 0.005 && std::fabs(vw) < 0.005) {
        if (std::fabs(last_gyro_z) > 0.08 || recent_gnss_speed > 0.10) {
            if (zero_fault_count_ < 100) ++zero_fault_count_;
            if (zero_fault_count_ >= 5) {
                healthy_ = false;
            }
        }
    } else if (std::fabs(vx) > 0.01 || std::fabs(vw) > 0.02) {
        zero_fault_count_ = 0;
        healthy_ = true;
    }

    if (has_odom_ && healthy_) {
        const double dt = t - last_time_;
        if (dt > 0.0 && dt < 0.5) {
            seg_dist_ += last_vx_ * dt;
        }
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
    if (!healthy_ || std::fabs(avg_odom_vx) <= 0.08 || std::fabs(dist_odom_raw) <= 0.25) {
        return;
    }
    const double s_meas = math::Clamp(dist_gnss_xy / std::fabs(dist_odom_raw), 0.5, 2.0);
    const double gain = (scale_updates_ < 10) ? 0.25 : 0.06;
    odom_scale_ = math::Clamp(odom_scale_ + gain * (s_meas - odom_scale_), 0.6, 1.8);
    ++scale_updates_;
}

// ===================== GnssGuard =====================

void GnssGuard::Reset() {
    has_fix_ = false;
    last_fix_time_ = 0.0;
    last_body_pos_.setZero();
    recent_speed_ = 0.0;
    observed_max_speed_ = 0.5;
    anchor_valid_ = false;
    anchor_time_ = 0.0;
    anchor_pos_.setZero();
    accum_dyaw_ = 0.0;
    heading_count_ = 0;
}

bool GnssGuard::OnAcceptedFix(double t, const Vec3d& body_pos, double est_gnss_xy_std,
                              double max_robot_speed, const OdomGuard& odom_guard,
                              double current_yaw, bool allow_blind_first_lock,
                              double& rtk_heading_out, double& heading_std_out,
                              double& seg_dist_out, double& seg_odom_dist_out, double& seg_mean_ovx_out) {
    if (has_fix_) {
        const double dt_prev = t - last_fix_time_;
        if (dt_prev > 0.05 && dt_prev < 5.0) {
            const double inst_spd = (body_pos - last_body_pos_).head<2>().norm() / dt_prev;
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
        anchor_valid_ = true;
        anchor_time_ = t;
        anchor_pos_ = body_pos;
        accum_dyaw_ = 0.0;
        return false;
    }

    const double dt_seg = t - anchor_time_;
    if (dt_seg < 0.0 || dt_seg > 6.0 || std::fabs(accum_dyaw_) > 0.15) {
        anchor_time_ = t;
        anchor_pos_ = body_pos;
        accum_dyaw_ = 0.0;
        return false;
    }

    const Vec3d diff = body_pos - anchor_pos_;
    const double dist_xy = diff.head<2>().norm();
    const double min_dist = std::max(0.45, 4.0 * est_gnss_xy_std);

    if (dt_seg >= 0.5 && dist_xy >= min_dist) {
        const double avg_spd = dist_xy / dt_seg;
        bool valid_heading = false;

        if (avg_spd >= 0.10 && avg_spd <= max_robot_speed) {
            const double raw_cog = std::atan2(diff.y(), diff.x());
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
                // 无里程计冷启动且无磁力计时，首段直线允许盲锁（假设起步前向行驶）
                if (allow_blind_first_lock && heading_count_ == 0) {
                    dir_sign = 1;
                    have_dir = true;
                } else if (std::cos(raw_cog - current_yaw) > 0.35) {
                    dir_sign = 1;
                    have_dir = true;
                }
            }

            if (have_dir) {
                rtk_heading_out = (dir_sign > 0) ? raw_cog : math::WrapToPi(raw_cog + M_PI);
                heading_std_out = math::Clamp(std::max(0.06, est_gnss_xy_std) / dist_xy, 0.03, 0.20);
                seg_dist_out = dist_xy;
                seg_odom_dist_out = 0.0;
                seg_mean_ovx_out = odom_ok ? odom_guard.GetSegmentMeanVx() : 0.0;
                valid_heading = true;
            }
        }

        anchor_time_ = t;
        anchor_pos_ = body_pos;
        accum_dyaw_ = 0.0;
        return valid_heading;
    }

    return false;
}

// ===================== StaticDetector =====================

void StaticDetector::Configure(double static_gyro_std, double static_acce_std) {
    gyro_thresh_ = math::Clamp(5.0 * static_gyro_std, 0.025, 0.08);
    acce_thresh_ = math::Clamp(5.0 * static_acce_std, 0.20, 0.60);
    Reset();
}

void StaticDetector::Reset() {
    calm_count_ = 0;
    is_static_ = false;
}

bool StaticDetector::Update(const Vec3d& gyro_unbiased, const Vec3d& acce_unbiased, double g_norm,
                            bool odom_fresh_healthy, double odom_vx, double odom_vw,
                            bool gnss_fresh, double gnss_speed) {
    const bool imu_calm = (gyro_unbiased.norm() < gyro_thresh_) &&
                          (std::fabs(acce_unbiased.norm() - g_norm) < acce_thresh_);
    if (imu_calm) {
        if (calm_count_ < 100) ++calm_count_;
    } else {
        calm_count_ = 0;
    }

    const bool odom_static = !odom_fresh_healthy ||
                             (std::fabs(odom_vx) < 0.02 && std::fabs(odom_vw) < 0.03);
    const bool gnss_static = !gnss_fresh || (gnss_speed < 0.08);

    is_static_ = (calm_count_ >= 8) && odom_static && gnss_static;
    return is_static_;
}

}  // namespace pose_fusion
