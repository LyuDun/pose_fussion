#ifndef POSE_FUSSION_HPP
#define POSE_FUSSION_HPP

#include "eskf.hpp"
#include "static_imu_init.hpp"
#include "utm_convert.h"

namespace pose_fusion {

class PoseFussion {
   public:
    PoseFussion(/* args */);
    ~PoseFussion();

    void IMUProcess(const IMU& imu);
    void GNSSProcess(const GNSS& gnss);
    void OdomProcess(const Odom& odom);
    void MagProcess(const Mag& magnet);
    void InitProcess(const IMU& imu, const Mag& magnet);
    bool IsIMUInit() {
        return imu_inited;
    }
    void GetPose(float &x, float &y, float &z);
    void GetRotation(float &roll, float &pitch, float &yaw);

private:
    // 初始化器
    pose_fusion::StaticIMUInit imu_init;  // 使用默认配置
    pose_fusion::ESKF eskf;
    bool use_odom_      = false;
    bool use_gnss_      = true;
    bool use_mag_       = true;
    bool imu_inited     = false;
    bool gnss_inited    = false;
    bool first_gnss_set = false;
    Vec3f origin        = Vec3f::Zero();
    Vec2f antenna_pos   = Vec2f(-0.05, -0.02);  // 安装位置
    float antenna_angle= 0.0;

    // 融合状态
    NavStatef state_;

    // 低通滤波器
    math::LowPassFilter<Vec3f> low_pass_filter_;
    // 滑动均值滤波器
    math::MovingAverageFilter<Vec3f> moving_average_filter_;
};

}  // namespace pose_fusion

#endif