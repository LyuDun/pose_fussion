#ifndef COMMON_IMU_H
#define COMMON_IMU_H

#include <memory>
#include "eigen_types.h"

namespace pose_fusion {

/// IMU 读数
struct IMU {
    IMU() = default;
    IMU(double t, const Vec3d& gyro, const Vec3d& acce, const Vec3d& mag) : timestamp_(t), gyro_(gyro), acce_(acce), mag_(mag) {}

    double timestamp_ = 0.0;
    Vec3d gyro_ = Vec3d::Zero();
    Vec3d acce_ = Vec3d::Zero();
    Vec3d mag_  = Vec3d::Zero();
};
}  // namespace pose_fusion

using IMUPtr = std::shared_ptr<pose_fusion::IMU>;

#endif  // COMMON_IMU_H
