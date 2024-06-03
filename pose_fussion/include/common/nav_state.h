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
    explicit NavState(double time, const SO3& R = SO3(), const Vec3d& t = Vec3d::Zero(), const Vec3d& v = Vec3d::Zero(),
                      const Vec3d& bg = Vec3d::Zero(), const Vec3d& ba = Vec3d::Zero())
        : timestamp_(time), R_(R), p_(t), v_(v), bg_(bg), ba_(ba) {}

    // from pose and vel
    NavState(double time, const SE3& pose, const Vec3d& vel = Vec3d::Zero())
        : timestamp_(time), R_(pose.so3()), p_(pose.translation()), v_(vel) {}

    /// 转换到Sophus
    SE3 GetSE3() const { return SE3(R_, p_); }

    /**
     * @brief 获取坐标
     * 
     * @param x 
     * @param y 
     * @param z 
     */
    void GetPose(double &x, double &y, double &z) {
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
    void GetRollPitchYaw(double& roll, double& pitch, double& yaw) {
        // ZYX顺序
        // Vec3d euler_angles = SE3(R_, p_).unit_quaternion().toRotationMatrix().eulerAngles(2, 1, 0);
        // Vec3d euler_angles = R_.unit_quaternion().toRotationMatrix().eulerAngles(2, 1, 0);
        // roll               = euler_angles(0);
        // pitch              = euler_angles(1);
        // yaw                = euler_angles(2);
        roll  = R_.angleX();
        pitch = R_.angleY();
        yaw   = R_.angleZ();
    }

    void GetVelocity(double& vx, double& vw) {
        vx = v_(0, 0);
        vw = v_(2, 0);
    }

    friend std::ostream& operator<<(std::ostream& os, const NavState<T>& s) {
        os << "p: " << s.p_.transpose() << ", v: " << s.v_.transpose()
           << ", q: " << s.R_.unit_quaternion().coeffs().transpose() << ", bg: " << s.bg_.transpose()
           << ", ba: " << s.ba_.transpose();
        return os;
    }

    double timestamp_ = 0;    // 时间
    SO3 R_;                   // 旋转
    Vec3d p_ = Vec3d::Zero();   // 平移
    Vec3d v_ = Vec3d::Zero();   // 速度
    Vec3d bg_ = Vec3d::Zero();  // gyro 零偏
    Vec3d ba_ = Vec3d::Zero();  // acce 零偏
};

using NavStated = NavState<double>;
using NavStatef = NavState<float>;

}  // namespace pose_fusion

#endif
