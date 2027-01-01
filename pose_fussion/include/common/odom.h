#ifndef COMMON_ODOM_H
#define COMMON_ODOM_H

#include <memory>
#include "eigen_types.h"

namespace pose_fusion {

struct Odom {
    Odom() = default;
    Odom(double timestamp, double vx, double vw)
        : timestamp_(timestamp), vx_(vx), vw_(vw), velocity_(vx, 0.0, vw) {}
    Odom(double timestamp, const Vec3d& velocity)
        : timestamp_(timestamp), vx_(velocity.x()), vw_(velocity.z()), velocity_(velocity) {}

    double timestamp_ = 0.0;
    double vx_ = 0.0;
    double vw_ = 0.0;
    Vec3d velocity_ = Vec3d::Zero();
};

}  // namespace pose_fusion

using OdomPtr = std::shared_ptr<pose_fusion::Odom>;

#endif  // COMMON_ODOM_H
