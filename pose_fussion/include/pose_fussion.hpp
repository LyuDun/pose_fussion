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
    void GetVelocity(double &vx, double &vw);

private:
    // 初始化器
    pose_fusion::StaticIMUInit imu_init;  // 使用默认配置
    pose_fusion::ESKF eskf;
    bool use_odom_      = true;
    bool use_gnss_      = true;
    bool use_mag_       = true;
    bool imu_inited     = false;
    bool gnss_inited    = false;
    bool first_gnss_set = false;
    Vec3d origin        = Vec3d::Zero();
    Vec3d antenna_pos   = Vec3d(-0.05, 0.14, 0.0);  // 安装位置
    double antenna_angle= 0.0;
    bool is_static_     = false;

    // 融合状态
    NavStatef state_;

    // 低通滤波器
    // math::LowPassFilter<Vec3d> acc_low_pass_filter_;
    // math::HighPassFilter<Vec3d> gyro_high_pass_filter_;
    // 滑动均值滤波器
    math::MovingAverageFilter<Vec3d> acc_moving_average_filter_;
    math::MovingAverageFilter<Vec3d> gyro_moving_average_filter_;
    int gnss_filter_window_size_ = 3;
    math::MovingAverageFilter<Vec3d> gnss_moving_average_filter_;
    math::MovingAverageFilter<Vec3d> mag_moving_average_filter_;
    math::MovingAverageFilter<Vec3d> odom_moving_average_filter_;
    int odom_filter_window_size_ = 20;
};

}  // namespace pose_fusion

#endif