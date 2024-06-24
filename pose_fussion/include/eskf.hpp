#ifndef POSE_FUSSION_ESKF_HPP
#define POSE_FUSSION_ESKF_HPP

#include "common/eigen_types.h"
#include "common/gnss.h"
#include "common/imu.h"
#include "common/mag.h"
#include "common/math_utils.h"
#include "common/nav_state.h"
#include "common/odom.h"
#include "pose_fussion_struct.hpp"

namespace pose_fusion {

/**
 * 书本第3章介绍的误差卡尔曼滤波器
 * 可以指定观测GNSS的读数，GNSS应该事先转换到车体坐标系
 *
 * 本书使用18维的ESKF，标量类型可以由S指定，默认取double
 * 变量顺序：p, v, R, bg, ba, grav，与书本对应
 * @tparam S    状态变量的精度，取float或double
 */
class ESKF {
   public:
    /// 类型定义
    using MotionNoiseT = Mat18d;  // 运动噪声类型
    using OdomNoiseT = Mat3d;      // 里程计噪声类型
    using GnssNoiseT = Mat6d;      // GNSS噪声类型
    using MagNoiseT = Mat3d;      // 磁力计噪声类型

    /**
     * 初始零偏取零
     */
    ESKF(ESKF_Options option = ESKF_Options()) : options_(option) { BuildNoise(option); }

    /**
     * 设置初始条件
     * @param options 噪声项配置
     * @param init_bg 初始零偏 陀螺
     * @param init_ba 初始零偏 加计
     * @param init_ba 初始零偏 磁力
     * @param gravity 重力
     */
    void SetInitialConditions(ESKF_Options options, const Vec3d& init_bg, const Vec3d& init_ba, const Vec3d& gravity = Vec3d(0, 0, -9.8), const double& origin_mag_yaw = 0.0);

    /// 使用IMU递推
    bool Predict(const IMU& imu);

    /// 使用轮速计观测
    bool ObserveWheelSpeed(const Odom& odom);

    /// 使用GPS观测
    bool ObserveGps(const GNSS& gnss);

    // 使用磁力计数据进行观测
    bool ObserveMag(const Mag& magnet);

    /**
     * 使用SE3进行观测
     * @param pose  观测位姿
     * @param trans_noise 平移噪声
     * @param ang_noise   角度噪声
     * @return
     */
    bool ObserveSE3(const SE3& pose, double trans_noise = 0.1, double ang_noise = 1.0 * math::kDEG2RAD);

    /// accessors
    /// 获取全量状态
    NavStatef GetNominalState() const { return NavStatef(current_time_, R_, p_, v_, bg_, ba_); }

    /// 获取SE3 状态
    SE3 GetNominalSE3() const { return SE3(R_, p_); }

    SO3 GetR() const {return R_;}

    /// 设置状态X
    void SetX(const NavStatef& x, const Vec3d& grav) {
        current_time_ = x.timestamp_;
        R_ = x.R_;
        p_ = x.p_;
        v_ = x.v_;
        bg_ = x.bg_;
        ba_ = x.ba_;
        g_ = grav;
    }

    /// 设置协方差
    void SetCov(const Mat18d& cov) { cov_ = cov; }

    /// 获取重力
    Vec3d GetGravity() const { return g_; }

   private:
    void BuildNoise(const ESKF_Options& options);

    /// 更新名义状态变量，重置error state
    void UpdateAndReset();

    /// 对P阵进行投影，参考式(3.63)
    void ProjectCov();

   private:
    /// 成员变量
    double current_time_ = 0.0;  // 当前时间

    /// 名义状态
    Vec3d p_ = Vec3d::Zero();
    Vec3d v_ = Vec3d::Zero();
    SO3 R_;

    // 初始值
    Vec3d bg_ = Vec3d::Zero();
    Vec3d ba_ = Vec3d::Zero();
    Vec3d g_{0, 0, -9.81};
    double origin_mag_yaw_ = 0.0;

    /// 误差状态
    Vec18d dx_ = Vec18d::Zero();

    /// 协方差阵
    Mat18d cov_ = Mat18d::Identity();

    /// 噪声阵
    MotionNoiseT Q_ = MotionNoiseT::Zero();
    OdomNoiseT odom_noise_ = OdomNoiseT::Zero();
    GnssNoiseT gnss_noise_ = GnssNoiseT::Zero();
    MagNoiseT mag_noise_   = MagNoiseT::Zero();

    /// 标志位
    bool first_gnss_ = true;  // 是否为第一个gnss数据

    /// 配置项
    ESKF_Options options_;
};


}  // namespace pose_fusion

#endif  // POSE_FUSSION_ESKF_HPP
