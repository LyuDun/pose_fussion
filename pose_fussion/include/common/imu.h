#ifndef COMMON_IMU_H
#define COMMON_IMU_H

#include <memory>
#include "eigen_types.h"

namespace pose_fusion {

/// IMU 读数
struct IMU {
    IMU() = default;
    IMU(float t, const Vec3f& gyro, const Vec3f& acce) : timestamp_(t), gyro_(gyro), acce_(acce) {}

    float timestamp_ = 0.0;
    Vec3f gyro_ = Vec3f::Zero();
    Vec3f acce_ = Vec3f::Zero();
};
}  // namespace pose_fusion

using IMUPtr = std::shared_ptr<pose_fusion::IMU>;

#endif  // COMMON_IMU_H
