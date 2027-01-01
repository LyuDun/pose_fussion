#ifndef POSE_FUSSION_HPP
#define POSE_FUSSION_HPP

#include "pose_fussion_struct.hpp"
#include "raw_data_adapter.hpp"
#include "riekf.hpp"
#include "sensor_health.hpp"
#include "static_imu_init.hpp"
#include "utm_convert.h"

namespace pose_fusion {

/**
 * 双层自适应容错位姿融合框架：
 *   - 局部层 (local_filter_): 仅融合 IMU + 轮速/NHC + 重力 + ZUPT/ZARU，绝对连续不跳变，适合控车
 *   - 全局层 (global_filter_): 融合 IMU + 轮速/NHC + RTK GNSS + 三层抗干扰磁力计 + RTK 航向
 * 全部传感器均支持运行期缺失/离线/强干扰自动降级与在线自标定 (RA-EKF + Wheel Scale + Hard-Iron)。
 */
class PoseFussion {
   public:
    explicit PoseFussion(const RobotBasicConfig& config = RobotBasicConfig());
    ~PoseFussion();

    void IMUProcess(const IMU& imu);
    void GNSSProcess(const GNSS& gnss);
    void OdomProcess(const Odom& odom);
    void MagProcess(const Mag& magnet);
    void InitProcess(const IMU& imu, const Mag& magnet);

    bool IsIMUInit() const { return imu_inited_; }

    /// 全局融合位姿 (map/ENU 系，兼容旧接口)
    void GetPose(double& x, double& y, double& z) const;
    void GetRotation(double& roll, double& pitch, double& yaw) const;
    void GetVelocity(double& vx, double& vw) const;

    /// 局部连续位姿 (odom 系，无 RTK 跳变)
    void GetLocalPose(double& x, double& y, double& z) const;
    void GetLocalRotation(double& roll, double& pitch, double& yaw) const;
    void GetLocalVelocity(double& vx, double& vw) const;

    /// 诊断与极简配置接口
    SensorHealthStatus GetSensorHealth() const;
    FusionMode GetFusionMode() const;

    void SetUseGnss(bool enable) { config_.use_gnss = enable; }
    void SetUseMag(bool enable) { config_.use_mag = enable; }
    void SetUseOdom(bool enable) { config_.use_odom = enable; }
    void SetLeverArm(const Vec3d& lever_arm) { config_.gnss_lever_arm = lever_arm; }
    void EnableRawDataAdapter(bool enable, bool fix_legacy_ddmm = false);

   private:
    void FinalizeInit();
    void UpdateCurrentMode(double t_now);

   private:
    RobotBasicConfig config_;
    RIEKF_Options options_;

    // 可选运行时原始数据清洗层（干净数据模式下可关闭）
    bool use_raw_adapter_ = false;
    RawDataAdapter raw_adapter_;

    // 初始化器与双层 SE_2(3) RI-EKF
    StaticIMUInit imu_init_;
    RIEKF local_filter_;
    RIEKF global_filter_;

    // 自适应传感器健康与抗干扰模块
    MagGuard mag_guard_;
    OdomGuard odom_guard_;
    GnssGuard gnss_guard_;
    RtkConsistencyGuard rtk_guard_;
    TrajectoryYawAligner traj_aligner_;
    StaticDetector static_detector_;

    bool imu_inited_ = false;
    bool gnss_inited_ = false;
    bool first_gnss_set_ = false;
    bool yaw_locked_ = false;
    bool has_gnss_fix_time_ = false;
    double last_gnss_fix_time_ = 0.0;
    Vec3d origin_ = Vec3d::Zero();

    bool last_imu_valid_ = false;
    double last_imu_time_ = 0.0;
    double gyro_accum_yaw_ = 0.0;
    double last_unbiased_gz_ = 0.0;
    double last_sensor_time_ = 0.0;

    bool mag_init_seen_ = false;
    FusionMode mode_ = FusionMode::UNINITIALIZED;

    NavStatef global_state_;
    NavStatef local_state_;
};

}  // namespace pose_fusion

#endif  // POSE_FUSSION_HPP
