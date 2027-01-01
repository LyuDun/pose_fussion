#include "raw_data_adapter.hpp"

#include <cmath>

namespace pose_fusion {

void RawDataAdapter::Reset() {
    time_ref_inited_ = false;
    time_ref_ = 0.0;
    wrap_offset_ = 0.0;
}

bool RawDataAdapter::UnwrapTimestamp(double raw_t, double& clean_t) {
    if (!std::isfinite(raw_t)) {
        return false;
    }
    if (!options_.enable_clock_unwrap_) {
        clean_t = raw_t;
        return true;
    }
    if (!time_ref_inited_) {
        time_ref_inited_ = true;
        time_ref_ = raw_t;
        wrap_offset_ = 0.0;
        clean_t = raw_t;
        return true;
    }

    double candidate = raw_t + wrap_offset_;
    while (candidate - time_ref_ < -2000.0) {
        candidate += kClockWrapPeriod;
    }
    while (candidate - time_ref_ > 2000.0) {
        candidate -= kClockWrapPeriod;
    }

    if (candidate < time_ref_ - options_.max_backward_sec_) {
        return false;
    }
    if (candidate > time_ref_ && (candidate - time_ref_) < 120.0) {
        time_ref_ = candidate;
        wrap_offset_ = std::round((candidate - raw_t) / kClockWrapPeriod) * kClockWrapPeriod;
    }
    clean_t = candidate;
    return true;
}

double RawDataAdapter::InvertLegacyDdmm(double val, int expected_min) const {
    const double deg = std::floor(val);
    double minute = static_cast<double>(expected_min);
    double frac_min = (val - (deg + minute / 60.0)) * 36.0;
    if (frac_min < 0.0 || frac_min >= 1.0) {
        minute = std::floor((val - deg) * 60.0);
        frac_min = (val - (deg + minute / 60.0)) * 36.0;
    }
    return deg + (minute + frac_min) / 60.0;
}

bool RawDataAdapter::SanitizeIMU(const IMU& raw, IMU& clean) {
    if (!raw.gyro_.allFinite() || !raw.acce_.allFinite()) {
        return false;
    }
    double t = 0.0;
    if (!UnwrapTimestamp(raw.timestamp_, t)) {
        return false;
    }
    clean = raw;
    clean.timestamp_ = t;
    return true;
}

bool RawDataAdapter::SanitizeMag(const Mag& raw, Mag& clean) {
    if (!raw.mag_.allFinite() || raw.mag_.norm() < 1e-3) {
        return false;
    }
    double t = 0.0;
    if (!UnwrapTimestamp(raw.timestamp_, t)) {
        return false;
    }
    clean = raw;
    clean.timestamp_ = t;
    return true;
}

bool RawDataAdapter::SanitizeOdom(const Odom& raw, Odom& clean) {
    if (!std::isfinite(raw.vx_) || !std::isfinite(raw.vw_)) {
        return false;
    }
    if (std::fabs(raw.vx_) > options_.max_odom_vx_ || std::fabs(raw.vw_) > options_.max_odom_vw_) {
        return false;
    }
    double t = 0.0;
    if (!UnwrapTimestamp(raw.timestamp_, t)) {
        return false;
    }
    clean = Odom(t, raw.vx_, raw.vw_);
    return true;
}

bool RawDataAdapter::SanitizeGNSS(const GNSS& raw, GNSS& clean) {
    if (!raw.lat_lon_alt_.allFinite()) {
        return false;
    }
    double t = 0.0;
    if (!UnwrapTimestamp(raw.unix_time_, t)) {
        return false;
    }
    clean = raw;
    clean.unix_time_ = t;
    if (options_.fix_legacy_ddmm_bug_) {
        clean.lat_lon_alt_[0] = InvertLegacyDdmm(clean.lat_lon_alt_[0], options_.legacy_lat_min_);
        clean.lat_lon_alt_[1] = InvertLegacyDdmm(clean.lat_lon_alt_[1], options_.legacy_lon_min_);
    }
    if (std::fabs(clean.lat_lon_alt_[0]) > 85.0 || std::fabs(clean.lat_lon_alt_[1]) > 180.0) {
        return false;
    }
    return true;
}

}  // namespace pose_fusion
