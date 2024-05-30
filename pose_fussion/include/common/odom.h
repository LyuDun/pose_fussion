#ifndef COMMON_ODOM_H
#define COMMON_ODOM_H

#include <memory>

namespace pose_fusion {

struct Odom {
    Odom() {}
    Odom(double timestamp, double vx, double vw) : timestamp_(timestamp), vx_(vx), vw_(vw) {}

    double timestamp_ = 0.0;
    double vx_ = 0.0;
    double vw_ = 0.0;
};

}  // namespace pose_fusion

using OdomPtr = std::shared_ptr<pose_fusion::Odom>;

#endif  // COMMON_ODOM_H
