#ifndef COMMON_MAG_H
#define COMMON_MAG_H

#include <memory>
#include "eigen_types.h"

namespace pose_fusion {

struct Mag {
    Mag() {}
    Mag(double timestamp, const Vec3d& mag) : timestamp_(timestamp), mag_(mag) {}
    
    double timestamp_ = 0.0;
    Vec3d mag_;
};

}  // namespace pose_fusion

using MagPtr = std::shared_ptr<pose_fusion::Mag>;

#endif  // COMMON_MAG_H
