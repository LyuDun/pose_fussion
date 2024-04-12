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
    using Vec3 = Eigen::Matrix<T, 3, 1>;
    using SO3 = Sophus::SO3<T>;

    NavState() = default;

    // from time, R, p, v, bg, ba
    explicit NavState(double time, const SO3& R = SO3(), const Vec3& t = Vec3::Zero(), const Vec3& v = Vec3::Zero(),
                      const Vec3& bg = Vec3::Zero(), const Vec3& ba = Vec3::Zero())
        : timestamp_(time), R_(R), p_(t), v_(v), bg_(bg), ba_(ba) {}

    // from pose and vel
    NavState(double time, const SE3& pose, const Vec3& vel = Vec3::Zero())
        : timestamp_(time), R_(pose.so3()), p_(pose.translation()), v_(vel) {}

    /// 转换到Sophus
    Sophus::SE3<T> GetSE3() const { return SE3(R_, p_); }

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

    friend std::ostream& operator<<(std::ostream& os, const NavState<T>& s) {
        os << "p: " << s.p_.transpose() << ", v: " << s.v_.transpose()
           << ", q: " << s.R_.unit_quaternion().coeffs().transpose() << ", bg: " << s.bg_.transpose()
           << ", ba: " << s.ba_.transpose();
        return os;
    }

    double timestamp_ = 0;    // 时间
    SO3 R_;                   // 旋转
    Vec3 p_ = Vec3::Zero();   // 平移
    Vec3 v_ = Vec3::Zero();   // 速度
    Vec3 bg_ = Vec3::Zero();  // gyro 零偏
    Vec3 ba_ = Vec3::Zero();  // acce 零偏
};

using NavStated = NavState<double>;
using NavStatef = NavState<float>;

}  // namespace pose_fusion

#endif
