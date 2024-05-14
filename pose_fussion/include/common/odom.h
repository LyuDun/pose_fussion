#ifndef COMMON_ODOM_H
#define COMMON_ODOM_H

#include <memory>

namespace pose_fusion {

struct Odom {
    Odom() {}
    Odom(float timestamp, float left_pulse, float right_pulse)
        : timestamp_(timestamp), left_pulse_(left_pulse), right_pulse_(right_pulse) {}

    float timestamp_ = 0.0;
    float left_pulse_ = 0.0;  // 左右轮的单位时间转过的脉冲数
    float right_pulse_ = 0.0;
};

}  // namespace pose_fusion

using OdomPtr = std::shared_ptr<pose_fusion::Odom>;

#endif  // COMMON_ODOM_H
