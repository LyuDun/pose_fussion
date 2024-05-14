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

    float init_time = imu.timestamp_ - init_start_time_;  // 初始化经过时间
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

// 添加IMU和磁力计数据进行初始化
bool StaticIMUInit::AddIMUMag(const IMU& imu, const Mag& magnet) {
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

    float init_time = imu.timestamp_ - init_start_time_;  // 初始化经过时间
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
    // std::cout << imu.gyro_ << std::endl;
    // std::cout << imu.acce_ << std::endl;
    // std::cout << magnet.mag_ << std::endl;
    // 计算均值和方差
    Vec3f mean_gyro, mean_acce, mean_mag;
    math::ComputeMeanAndCovDiag(init_imu_deque_, mean_gyro, cov_gyro_, [](const IMU& imu) { return imu.gyro_; });
    math::ComputeMeanAndCovDiag(init_imu_deque_, mean_acce, cov_acce_, [this](const IMU& imu) { return imu.acce_; });
    math::ComputeMeanAndCovDiag(init_mag_deque_, mean_mag, cov_mag_, [this](const Mag& magnet) { return magnet.mag_.normalized(); });

    // 以acce均值为方向，取9.8长度为重力
    std::cout << "mean acce: " << mean_acce.transpose() << std::endl;
    gravity_ = -mean_acce / mean_acce.norm() * options_.gravity_norm_;

    // 重新计算加计的协方差
    math::ComputeMeanAndCovDiag(init_imu_deque_, mean_acce, cov_acce_,
                                [this](const IMU& imu) { return imu.acce_ + gravity_; });

    // 检查IMU噪声
    // if (cov_gyro_.norm() > options_.max_static_gyro_var) {
    //     std::cout << "陀螺仪测量噪声太大" << cov_gyro_.norm() << " > " << options_.max_static_gyro_var << std::endl;
    //     return false;
    // }
    // if (cov_acce_.norm() > options_.max_static_acce_var) {
    //     std::cout << "加计测量噪声太大" << cov_acce_.norm() << " > " << options_.max_static_acce_var << std::endl;
    //     return false;
    // }

    // Step 1: 计算初始航向角
    Vec3f normalized_mag = mean_mag.normalized();
    float heading_rad   = atan2(normalized_mag.y(), normalized_mag.x());
    std::cout << "heading_rad" << heading_rad << std::endl;
    // Step 2: 使用加速度计数据计算设备的倾斜角度
    float roll  = atan2(mean_acce[1], mean_acce[2]);
    float pitch = atan2(-mean_acce[0], sqrt(mean_acce[1] * mean_acce[1] + mean_acce[2] * mean_acce[2]));
    // Step 3: 校正航向角
    // 用倾斜角度校正初始航向角
    origin_mag_yaw_ = WRAP_TO_PI(heading_rad + roll * sin(heading_rad) * tan(pitch));
    std::cout << "origin_mag_yaw_:" << origin_mag_yaw_ << " -> " << RAD2DEG(origin_mag_yaw_) << std::endl;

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
