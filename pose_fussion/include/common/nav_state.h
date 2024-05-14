#ifndef COMMON_NAV_STATE_H
#define COMMON_NAV_STATE_H

#include <sophus/so3.hpp>
#include "eigen_types.h"

namespace pose_fusion {

/**
 * 导航用的状态变量
 * @tparam T    标量类型
 *
 * 这是个封装好的类，部分程序使用本结构体，也有一部分程序使用散装的pvq，都是可以的
 */
template <typename T>
struct NavState {
    NavState() = default;

    // from time, R, p, v, bg, ba
    explicit NavState(float time, const SO3f& R = SO3f(), const Vec3f& t = Vec3f::Zero(), const Vec3f& v = Vec3f::Zero(),
                      const Vec3f& bg = Vec3f::Zero(), const Vec3f& ba = Vec3f::Zero())
        : timestamp_(time), R_(R), p_(t), v_(v), bg_(bg), ba_(ba) {}

    // from pose and vel
    NavState(float time, const SE3f& pose, const Vec3f& vel = Vec3f::Zero())
        : timestamp_(time), R_(pose.so3()), p_(pose.translation()), v_(vel) {}

    /// 转换到Sophus
    SE3f GetSE3() const { return SE3f(R_, p_); }

    /**
     * @brief 获取坐标
     * 
     * @param x 
     * @param y 
     * @param z 
     */
    void GetPose(float &x, float &y, float &z) {
        x = p_(0, 0);
        y = p_(1, 0);
        z = p_(2, 0);
    }

    /**
     * @brief 获取
     * 
     * @param roll 横滚角
     * @param pitch 俯仰角
     * @param yaw 航向
     */
    void GetRollPitchYaw(float& roll, float& pitch, float& yaw) {
        // ZYX顺序
        // Vec3d euler_angles = SE3f(R_, p_).unit_quaternion().toRotationMatrix().eulerAngles(2, 1, 0);
        // Vec3d euler_angles = R_.unit_quaternion().toRotationMatrix().eulerAngles(2, 1, 0);
        // roll               = euler_angles(0);
        // pitch              = euler_angles(1);
        // yaw                = euler_angles(2);
        roll  = R_.angleX();
        pitch = R_.angleY();
        yaw   = R_.angleZ();
    }

    friend std::ostream& operator<<(std::ostream& os, const NavState<T>& s) {
        os << "p: " << s.p_.transpose() << ", v: " << s.v_.transpose()
           << ", q: " << s.R_.unit_quaternion().coeffs().transpose() << ", bg: " << s.bg_.transpose()
           << ", ba: " << s.ba_.transpose();
        return os;
    }

    float timestamp_ = 0;    // 时间
    SO3f R_;                   // 旋转
    Vec3f p_ = Vec3f::Zero();   // 平移
    Vec3f v_ = Vec3f::Zero();   // 速度
    Vec3f bg_ = Vec3f::Zero();  // gyro 零偏
    Vec3f ba_ = Vec3f::Zero();  // acce 零偏
};

using NavStated = NavState<double>;
using NavStatef = NavState<float>;

}  // namespace pose_fusion

#endif
