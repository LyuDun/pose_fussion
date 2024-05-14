#ifndef POSE_FUSSION_STRUCT_HPP
#define POSE_FUSSION_STRUCT_HPP

#include "common/math_utils.h"

struct ESKF_Options {
    ESKF_Options() = default;
    /// IMU 测量与零偏参数
    float imu_dt_ = 0.01;  // IMU测量间隔
    // NOTE IMU噪声项都为离散时间，不需要再乘dt，可以由初始化器指定IMU噪声
    float gyro_var_ = 1e-5;       // 陀螺测量标准差
    float acce_var_ = 1e-2;       // 加计测量标准差
    float mag_var_  = 1e-2;       // 磁力计测量标准差
    float bias_gyro_var_ = 1e-6;  // 陀螺零偏游走标准差
    float bias_acce_var_ = 1e-4;  // 加计零偏游走标准差
    float bias_mag_var_  = 1e-3;  // 磁力计零偏游走标准差

    /// 里程计参数
    float odom_var_ = 0.5;
    float odom_span_ = 0.1;        // 里程计测量间隔
    float wheel_radius_ = 0.155;   // 轮子半径
    float circle_pulse_ = 1024.0;  // 编码器每圈脉冲数

    /// RTK 观测参数
    float gnss_pos_noise_    = 0.25;                                // GNSS位置噪声
    float gnss_height_noise_ = 0.25;                                // GNSS高度噪声
    float gnss_ang_noise_    = 1.0 * pose_fusion::math::kDEG2RAD;  // GNSS旋转噪声

    // 磁力计观测参数
    float mag_noise_ = 0.05;    // 磁力计测量噪声

    /// 其他配置
    bool update_bias_gyro_ = true;  // 是否更新陀螺bias
    bool update_bias_acce_ = true;  // 是否更新加计bias
};

struct StaticIMUInitOptions {
    StaticIMUInitOptions() = default;
    float init_time_seconds_ = 5.0;     // 静止时间
    int init_queue_max_size_ = 500;  // 初始化IMU队列最大长度
    int static_odom_pulse_ = 5;           // 静止时轮速计输出噪声
    float max_static_gyro_var = 0.5;     // 静态下陀螺测量方差
    float max_static_acce_var = 0.5;    // 静态下加计测量方差
    float gravity_norm_ = 9.81;          // 重力大小
    bool use_speed_for_static_checking_ = false;  // 是否使用odom来判断车辆静止（部分数据集没有odom选项）
};

#endif // POSE_FUSSION_STRUCT_HPP