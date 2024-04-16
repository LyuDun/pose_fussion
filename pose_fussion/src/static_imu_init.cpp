#include "static_imu_init.hpp"

namespace pose_fusion {

bool StaticIMUInit::AddIMU(const IMU& imu) {
    if (init_success_) {
        return true;
    }

    if (options_.use_speed_for_static_checking_ && !is_static_) {
        std::cout << "等待车辆静止" << std::endl;
        init_imu_deque_.clear();
        return false;
    }

    if (init_imu_deque_.empty()) {
        // 记录初始静止时间
        init_start_time_ = imu.timestamp_;
    }

    // 记入初始化队列
    init_imu_deque_.push_back(imu);

    double init_time = imu.timestamp_ - init_start_time_;  // 初始化经过时间
    if (init_time > options_.init_time_seconds_) {
        // 尝试初始化逻辑
        TryInit();
    }

    // 维持初始化队列长度
    while (init_imu_deque_.size() > options_.init_queue_max_size_) {
        init_imu_deque_.pop_front();
    }

    current_time_ = imu.timestamp_;
    return false;
}

bool StaticIMUInit::AddOdom(const Odom& odom) {
    // 判断车辆是否静止
    if (init_success_) {
        return true;
    }

    if (odom.left_pulse_ < options_.static_odom_pulse_ && odom.right_pulse_ < options_.static_odom_pulse_) {
        is_static_ = true;
    } else {
        is_static_ = false;
    }

    current_time_ = odom.timestamp_;
    return true;
}

// 添加IMU和磁力计数据
bool StaticIMUInit::AddIMUMagnet(const IMU& imu, const Magnet& magnet) {
    if (init_success_) {
        return true;
    }

    if (options_.use_speed_for_static_checking_ && !is_static_) {
        std::cout << "等待车辆静止" << std::endl;
        init_imu_deque_.clear();
        init_mag_deque_.clear();
        return false;
    }

    if (init_imu_deque_.empty()) {
        // 记录初始静止时间
        init_start_time_ = imu.timestamp_;
    }

    // 记入初始化队列
    init_imu_deque_.push_back(imu);
    init_mag_deque_.push_back(magnet);

    double init_time = imu.timestamp_ - init_start_time_;  // 初始化经过时间
    if (init_time > options_.init_time_seconds_) {
        // 尝试初始化逻辑
        TryInit();
    }

    // 维持初始化队列长度
    while (init_imu_deque_.size() > options_.init_queue_max_size_) {
        init_imu_deque_.pop_front();
        init_mag_deque_.pop_front();
    }

    current_time_ = imu.timestamp_;
    return false;
}

bool StaticIMUInit::TryInit() {
    if (init_imu_deque_.size() < 10) {
        return false;
    }

    // 计算均值和方差
    Vec3d mean_gyro, mean_acce, mean_mag;
    math::ComputeMeanAndCovDiag(init_imu_deque_, mean_gyro, cov_gyro_, [](const IMU& imu) { return imu.gyro_; });
    math::ComputeMeanAndCovDiag(init_imu_deque_, mean_acce, cov_acce_, [this](const IMU& imu) { return imu.acce_; });
    math::ComputeMeanAndCovDiag(init_mag_deque_, mean_mag,  cov_mag_, [this](const Magnet& mag) { return mag.mag_; });

    // 以acce均值为方向，取9.8长度为重力
    std::cout << "mean acce: " << mean_acce.transpose() << std::endl;
    gravity_ = -mean_acce / mean_acce.norm() * options_.gravity_norm_;

    // 重新计算加计的协方差
    math::ComputeMeanAndCovDiag(init_imu_deque_, mean_acce, cov_acce_,
                                [this](const IMU& imu) { return imu.acce_ + gravity_; });

    // 检查IMU噪声
    if (cov_gyro_.norm() > options_.max_static_gyro_var) {
        std::cout << "陀螺仪测量噪声太大" << cov_gyro_.norm() << " > " << options_.max_static_gyro_var << std::endl;
        return false;
    }

    if (cov_acce_.norm() > options_.max_static_acce_var) {
        std::cout << "加计测量噪声太大" << cov_acce_.norm() << " > " << options_.max_static_acce_var << std::endl;
        return false;
    }

    // 计算磁力计指向的初始航向角
    double accel_norm  = sqrt(mean_acce[0] * mean_acce[0] + mean_acce[1] * mean_acce[1] + mean_acce[2] * mean_acce[2]);
    double mag_norm    = sqrt(mean_mag[0] * mean_mag[0] + mean_mag[1] * mean_mag[1] + mean_mag[2] * mean_mag[2]);
    double norm_acce_x = mean_acce[0] / accel_norm;
    double norm_acce_y = mean_acce[1] / accel_norm;
    double norm_acce_z = mean_acce[2] / accel_norm;
    double norm_mag_x  = mean_mag[0] / mag_norm;
    double norm_mag_y  = mean_mag[1] / mag_norm;
    double norm_mag_z  = mean_mag[2] / mag_norm;
    // Calculate roll and pitch angles using accelerometer
    double roll  = atan2(norm_acce_y, sqrt(norm_acce_x * norm_acce_x + norm_acce_z * norm_acce_z));
    double pitch = atan2(-norm_acce_x, sqrt(norm_acce_y * norm_acce_y + norm_acce_z * norm_acce_z));
    // Calculate yaw angle using magnetometer
    double mag_roll =
        norm_mag_x * cos(pitch) + norm_mag_y * sin(roll) * sin(pitch) + norm_mag_z * cos(roll) * sin(pitch);
    double mag_pitch = norm_mag_y * cos(roll) - norm_mag_z * sin(roll);
    origin_mag_yaw_  = atan2(-mag_pitch, mag_roll);
    origin_mag_yaw_ = origin_mag_yaw_ * 180.0 / M_PI;
    std::cout << "origin_mag_yaw_: " << origin_mag_yaw_ << std::endl;

    // 估计测量噪声和零偏
    init_bg_ = mean_gyro;
    init_ba_ = mean_acce;
    init_bm_ = mean_mag;

    std::cout << "IMU 初始化成功，初始化时间= " << current_time_ - init_start_time_ << ", bg = " << init_bg_.transpose()
              << ", ba = " << init_ba_.transpose() << ", bm = " << init_bm_.transpose() << ", gyro sq = " << cov_gyro_.transpose()
              << ", acce sq = " << cov_acce_.transpose() << ", mag sq = " << cov_mag_.transpose() << ", grav = " << gravity_.transpose()
              << ", norm: " << gravity_.norm() << std::endl;
    std::cout << "mean_gyro: " << mean_gyro.transpose() << " mean_acce: " << mean_acce.transpose() << " mean_mag: " << mean_mag.transpose() << std::endl;
    init_success_ = true;
    return true;
}

}  // namespace pose_fusion
