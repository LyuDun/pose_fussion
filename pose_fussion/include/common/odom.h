#ifndef COMMON_ODOM_H
#define COMMON_ODOM_H

#include <memory>

namespace pose_fusion {

struct Odom {
    Odom() {}
    Odom(double timestamp, Vec3d velocity) : timestamp_(timestamp), velocity_(velocity) {}

    double timestamp_ = 0.0;
    Vec3d  velocity_;
};

}  // namespace pose_fusion

using OdomPtr = std::shared_ptr<pose_fusion::Odom>;

#endif  // COMMON_ODOM_H
