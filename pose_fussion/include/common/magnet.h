#ifndef COMMON_MAGNET_H
#define COMMON_MAGNET_H

#include <memory>

namespace pose_fusion {

struct Magnet {
    Magnet() {}
    Magnet(double timestamp, const Vec3d& mag) : timestamp_(timestamp), mag_(mag) {}
    
    double timestamp_ = 0.0;
    Vec3d mag_;
};

}  // namespace pose_fusion

using MagPtr = std::shared_ptr<pose_fusion::Magnet>;

#endif  // COMMON_MAGNET_H
