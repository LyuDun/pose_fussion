#ifndef POSE_FUSSION_RAW_DATA_ADAPTER_HPP
#define POSE_FUSSION_RAW_DATA_ADAPTER_HPP

#include "common/gnss.h"
#include "common/imu.h"
#include "common/mag.h"
#include "common/odom.h"

namespace pose_fusion {

struct RawDataAdapterOptions {
    bool enable_clock_unwrap_ = true;  // 展开 int32 微秒溢出 (4294.967296 s)
    bool fix_legacy_ddmm_bug_ = false; // 修正旧固件 ddmm->lla 5/3 倍缩放误差
    int legacy_lat_min_ = 33;          // 旧固件逆转换参考分 (纬度)
    int legacy_lon_min_ = 56;          // 旧固件逆转换参考分 (经度)
    double max_odom_vx_ = 5.0;         // 轮速异常限幅 (m/s)
    double max_odom_vw_ = 5.0;         // 轮速角速度异常限幅 (rad/s)
    double max_backward_sec_ = 0.5;    // 超过该值的回退时间戳视为野值丢弃
};

/**
 * 运行时原始数据清洗/转换适配层
 * 与干净的融合核心解耦：用于直接接入旧固件数据流时完成时钟展开、
 * 历史经纬度缩放bug修复、NaN/零模长/异常尖峰过滤。
 */
class RawDataAdapter {
   public:
    explicit RawDataAdapter(RawDataAdapterOptions options = RawDataAdapterOptions())
        : options_(options) {}

    void SetOptions(const RawDataAdapterOptions& options) { options_ = options; }
    const RawDataAdapterOptions& GetOptions() const { return options_; }
    void Reset();

    bool SanitizeIMU(const IMU& raw, IMU& clean);
    bool SanitizeMag(const Mag& raw, Mag& clean);
    bool SanitizeOdom(const Odom& raw, Odom& clean);
    bool SanitizeGNSS(const GNSS& raw, GNSS& clean);

   private:
    bool UnwrapTimestamp(double raw_t, double& clean_t);
    double InvertLegacyDdmm(double val, int expected_min) const;

   private:
    static constexpr double kClockWrapPeriod = 4294.967296;

    RawDataAdapterOptions options_;
    bool time_ref_inited_ = false;
    double time_ref_ = 0.0;
    double wrap_offset_ = 0.0;
};

}  // namespace pose_fusion

#endif  // POSE_FUSSION_RAW_DATA_ADAPTER_HPP
