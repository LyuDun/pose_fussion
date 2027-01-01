#include "static_imu_init.hpp"

#include <cmath>

namespace pose_fusion {

bool StaticIMUInit::AddIMU(const IMU& imu) {
    if (init_success_) {
        return true;
    }

    if (options_.use_speed_for_static_checking_ && !is_static_) {
        init_imu_deque_.clear();
        return false;
    }

    if (!init_imu_deque_.empty() && imu.timestamp_ < init_start_time_) {
        init_imu_deque_.clear();
    }

    if (init_imu_deque_.empty()) {
        // 记录初始静止时间
        init_start_time_ = imu.timestamp_;
    }

    // 记入初始化队列
    init_imu_deque_.push_back(imu);

    double init_time = imu.timestamp_ - init_start_time_;  // 初始化经过时间
    if (init_time >= options_.init_time_seconds_) {
        TryInit();
    }

    // 维持初始化队列长度
    while (static_cast<int>(init_imu_deque_.size()) > options_.init_queue_max_size_) {
        init_imu_deque_.pop_front();
        init_start_time_ = init_imu_deque_.front().timestamp_;
    }

    current_time_ = imu.timestamp_;
    return init_success_;
}

bool StaticIMUInit::AddOdom(const Odom& odom) {
    // 判断车辆是否静止
    if (init_success_) {
        return true;
    }

    if (std::fabs(odom.velocity_.x()) < options_.static_odom_v_ &&
        std::fabs(odom.velocity_.z()) < options_.static_odom_vw_) {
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
        init_imu_deque_.clear();
        init_mag_deque_.clear();
        return false;
    }

    if (!init_imu_deque_.empty() && imu.timestamp_ < init_start_time_) {
        init_imu_deque_.clear();
        init_mag_deque_.clear();
    }

    if (init_imu_deque_.empty()) {
        // 记录初始静止时间
        init_start_time_ = imu.timestamp_;
    }

    // 记入初始化队列
    init_imu_deque_.push_back(imu);
    init_mag_deque_.push_back(magnet);

    double init_time = imu.timestamp_ - init_start_time_;  // 初始化经过时间
    if (init_time >= options_.init_time_seconds_) {
        TryInit();
    }

    // 维持初始化队列长度
    while (static_cast<int>(init_imu_deque_.size()) > options_.init_queue_max_size_) {
        init_imu_deque_.pop_front();
        init_start_time_ = init_imu_deque_.front().timestamp_;
    }
    while (static_cast<int>(init_mag_deque_.size()) > options_.init_queue_max_size_) {
        init_mag_deque_.pop_front();
    }

    current_time_ = imu.timestamp_;
    return init_success_;
}

bool StaticIMUInit::TryInit() {
    if (init_imu_deque_.size() < 10) {
        return false;
    }

    // 计算均值和方差
    Vec3d mean_gyro, mean_acce;
    math::ComputeMeanAndCovDiag(init_imu_deque_, mean_gyro, cov_gyro_, [](const IMU& imu) { return imu.gyro_; });
    math::ComputeMeanAndCovDiag(init_imu_deque_, mean_acce, cov_acce_, [](const IMU& imu) { return imu.acce_; });

    if (mean_acce.norm() < 5.0) {
        std::cout << "加计均值异常: " << mean_acce.transpose() << std::endl;
        return false;
    }

    // 检查IMU静态噪声
    if (cov_gyro_.norm() > options_.max_static_gyro_var) {
        std::cout << "陀螺仪测量噪声太大: " << cov_gyro_.norm() << " > " << options_.max_static_gyro_var << std::endl;
        return false;
    }
    if (cov_acce_.norm() > options_.max_static_acce_var) {
        std::cout << "加计测量噪声太大: " << cov_acce_.norm() << " > " << options_.max_static_acce_var << std::endl;
        return false;
    }

    // 使用加速度计估计初始横滚角与俯仰角（ENU 世界系，重力为 (0, 0, -g)）
    const double roll = std::atan2(mean_acce.y(), mean_acce.z());
    const double pitch = std::atan2(-mean_acce.x(), std::hypot(mean_acce.y(), mean_acce.z()));

    // 计算初始采样周期
    if (init_imu_deque_.size() >= 2) {
        const double total_dt = init_imu_deque_.back().timestamp_ - init_imu_deque_.front().timestamp_;
        const double avg_dt = total_dt / static_cast<double>(init_imu_deque_.size() - 1);
        if (avg_dt > 1e-4 && avg_dt < 0.25) {
            est_imu_dt_ = avg_dt;
        }
    }

    // 计算磁力计均值、初始航向角与磁倾角（倾角补偿使用 +roll, +pitch）
    Vec3d mean_mag = Vec3d::Zero();
    origin_mag_yaw_ = 0.0;
    init_mag_norm_ = 0.0;
    init_mag_dip_ = 0.0;
    has_mag_ = false;
    if (init_mag_deque_.size() > 1) {
        math::ComputeMeanAndCovDiag(init_mag_deque_, mean_mag, cov_mag_, [](const Mag& m) { return m.mag_; });
        const double mag_norm = mean_mag.norm();
        if (mag_norm > 1e-3) {
            const Vec3d m_level = (SO3::rotY(pitch) * SO3::rotX(roll)) * mean_mag;
            const double mh = std::hypot(m_level.x(), m_level.y());
            if (mh > 1e-4) {
                init_mag_norm_ = mag_norm;
                init_mag_dip_ = std::atan2(m_level.z(), mh);
                has_mag_ = true;
                origin_mag_yaw_ = math::WrapToPi(std::atan2(m_level.x(), m_level.y()));
            }
        }
    }

    // 构造初始姿态与严格竖直的世界重力向量
    init_R_ = math::RPYToSO3(roll, pitch, origin_mag_yaw_);
    gravity_ = Vec3d(0.0, 0.0, -options_.gravity_norm_);

    // 零偏估计：加计零偏只扣除初始重力在车体系的投影，避免把地面坡度写入世界重力
    init_bg_ = mean_gyro;
    init_ba_ = mean_acce - init_R_.inverse() * (-gravity_);
    init_bm_ = mean_mag;

    std::cout << "IMU 初始化成功，初始化时间= " << current_time_ - init_start_time_
              << ", bg = " << init_bg_.transpose()
              << ", ba = " << init_ba_.transpose()
              << ", init rpy(deg) = [" << roll * math::kRAD2DEG << ", " << pitch * math::kRAD2DEG << ", "
              << origin_mag_yaw_ * math::kRAD2DEG << "]"
              << ", gyro sq = " << cov_gyro_.transpose()
              << ", acce sq = " << cov_acce_.transpose()
              << ", dt = " << est_imu_dt_
              << ", has_mag = " << (has_mag_ ? 1 : 0)
              << ", mag norm = " << init_mag_norm_
              << ", mag dip(deg) = " << init_mag_dip_ * math::kRAD2DEG
              << ", grav = " << gravity_.transpose() << std::endl;

    init_success_ = true;
    return true;
}

}  // namespace pose_fusion
