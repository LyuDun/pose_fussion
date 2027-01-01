#ifndef COMMON_NAV_STATE_H
#define COMMON_NAV_STATE_H

#include <sophus/so3.hpp>
#include "eigen_types.h"
#include "math_utils.h"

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

    // from time, R, p, v, bg, ba, omega
    explicit NavState(double time, const SO3& R = SO3(), const Vec3d& t = Vec3d::Zero(), const Vec3d& v = Vec3d::Zero(),
                      const Vec3d& bg = Vec3d::Zero(), const Vec3d& ba = Vec3d::Zero(),
                      const Vec3d& omega = Vec3d::Zero())
        : timestamp_(time), R_(R), p_(t), v_(v), bg_(bg), ba_(ba), omega_(omega) {}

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
    void GetPose(double& x, double& y, double& z) const {
        x = p_(0, 0);
        y = p_(1, 0);
        z = p_(2, 0);
    }

    /**
     * @brief 获取 ZYX 顺序欧拉角（roll, pitch, yaw）
     *
     * @param roll 横滚角
     * @param pitch 俯仰角
     * @param yaw 航向
     */
    void GetRollPitchYaw(double& roll, double& pitch, double& yaw) const {
        math::RotationToRPY(R_.matrix(), roll, pitch, yaw);
    }

    /**
     * @brief 获取车体坐标系前向线速度 vx 与偏航角速度 vw
     */
    void GetVelocity(double& vx, double& vw) const {
        const Vec3d v_body = R_.inverse() * v_;
        vx = v_body.x();
        vw = omega_.z();
    }

    friend std::ostream& operator<<(std::ostream& os, const NavState<T>& s) {
        os << "p: " << s.p_.transpose() << ", v: " << s.v_.transpose()
           << ", q: " << s.R_.unit_quaternion().coeffs().transpose() << ", bg: " << s.bg_.transpose()
           << ", ba: " << s.ba_.transpose() << ", omega: " << s.omega_.transpose();
        return os;
    }

    double timestamp_ = 0;         // 时间
    SO3 R_;                        // 旋转
    Vec3d p_ = Vec3d::Zero();      // 平移
    Vec3d v_ = Vec3d::Zero();      // 世界系速度
    Vec3d bg_ = Vec3d::Zero();     // gyro 零偏
    Vec3d ba_ = Vec3d::Zero();     // acce 零偏
    Vec3d omega_ = Vec3d::Zero();  // 去零偏后的车体系角速度
};

using NavStated = NavState<double>;
using NavStatef = NavState<float>;

}  // namespace pose_fusion

#endif
