#ifndef COMMON_MAG_H
#define COMMON_MAG_H

#include <memory>
#include "eigen_types.h"

namespace pose_fusion {

struct Mag {
    Mag() {}
    Mag(float timestamp, const Vec3f& mag) : timestamp_(timestamp), mag_(mag) {}
    
    float timestamp_ = 0.0;
    Vec3f mag_;
};

}  // namespace pose_fusion

using MagPtr = std::shared_ptr<pose_fusion::Mag>;

#endif  // COMMON_MAG_H
