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
    void GetPose(double &x, double &y, double &z);
    void GetRotation(double &roll, double &pitch, double &yaw);

private:
    // 初始化器
    pose_fusion::StaticIMUInit imu_init;  // 使用默认配置
    pose_fusion::ESKF eskf;
    bool use_odom_      = false;
    bool use_gnss_      = true;
    bool use_mag_       = false;
    bool imu_inited     = false;
    bool gnss_inited    = false;
    bool first_gnss_set = false;
    Vec3d origin        = Vec3d::Zero();
    Vec2d antenna_pos   = Vec2d::Zero();  // 安装位置
    double antenna_angle= 0.0;

    // 融合状态
    NavStated state_;
};

}  // namespace pose_fusion

#endif