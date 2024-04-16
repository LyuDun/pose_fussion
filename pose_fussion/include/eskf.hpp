#ifndef POSE_FUSSION_ESKF_HPP
#define POSE_FUSSION_ESKF_HPP

#include "common/eigen_types.h"
#include "common/gnss.h"
#include "common/imu.h"
#include "common/magnet.h"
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
    using SO3 = Sophus::SO3<double>;                     // 旋转变量类型
    using VecT = Eigen::Matrix<double, 3, 1>;            // 向量类型
    using Vec18T = Eigen::Matrix<double, 18, 1>;         // 18维向量类型
    using Mat3T = Eigen::Matrix<double, 3, 3>;           // 3x3矩阵类型
    using MotionNoiseT = Eigen::Matrix<double, 18, 18>;  // 运动噪声类型
    using OdomNoiseT = Eigen::Matrix<double, 3, 3>;      // 里程计噪声类型
    using GnssNoiseT = Eigen::Matrix<double, 6, 6>;      // GNSS噪声类型
    using MagnetNoiseT = Eigen::Matrix<double, 3, 3>;    // 磁力计噪声类型
    using Mat18T = Eigen::Matrix<double, 18, 18>;        // 18维方差类型
    using NavStateT = NavState<double>;                  // 整体名义状态变量类型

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
    void SetInitialConditions(ESKF_Options options, const VecT& init_bg, const VecT& init_ba, const VecT& init_bm, const VecT& gravity = VecT(0, 0, -9.8));

    /// 使用IMU递推
    bool Predict(const IMU& imu);

    /// 使用轮速计观测
    bool ObserveWheelSpeed(const Odom& odom);

    /// 使用GPS观测
    bool ObserveGps(const GNSS& gnss);

    /// 使用磁力计观测
    bool ObserveMagnet(const IMU& imu, const Magnet& mag);

    /**
     * 使用SE3进行观测
     * @param pose  观测位姿
     * @param trans_noise 平移噪声
     * @param ang_noise   角度噪声
     * @return
     */
    bool ObserveSE3(const SE3& pose, double trans_noise = 0.1, double ang_noise = 1.0 * math::kDEG2RAD, bool update_R = false);

    /// accessors
    /// 获取全量状态
    NavStateT GetNominalState() const { return NavStateT(current_time_, R_, p_, v_, bg_, ba_); }

    /// 获取SE3 状态
    SE3 GetNominalSE3() const { return SE3(R_, p_); }

    /// 设置状态X
    void SetX(const NavStated& x, const Vec3d& grav) {
        current_time_ = x.timestamp_;
        R_ = x.R_;
        p_ = x.p_;
        v_ = x.v_;
        bg_ = x.bg_;
        ba_ = x.ba_;
        g_ = grav;
    }

    /// 设置协方差
    void SetCov(const Mat18T& cov) { cov_ = cov; }

    /// 获取重力
    Vec3d GetGravity() const { return g_; }

    // 获取初始磁力
    VecT  GetInitBm() const { return bm_; }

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
    VecT p_ = VecT::Zero();
    VecT v_ = VecT::Zero();
    SO3 R_;

    // 零偏
    VecT bg_ = VecT::Zero(); // 陀螺初始零偏
    VecT ba_ = VecT::Zero(); // 加计初始零偏
    VecT bm_ = VecT::Zero(); // 磁力计初始零偏
    VecT g_{0, 0, -9.8};

    /// 误差状态
    Vec18T dx_ = Vec18T::Zero();

    /// 协方差阵
    Mat18T cov_ = Mat18T::Identity();

    /// 噪声阵
    MotionNoiseT Q_ = MotionNoiseT::Zero();
    OdomNoiseT odom_noise_ = OdomNoiseT::Zero();
    GnssNoiseT gnss_noise_ = GnssNoiseT::Zero();
    MagnetNoiseT mag_noise_ = MagnetNoiseT::Zero();

    /// 标志位
    bool first_gnss_ = true;  // 是否为第一个gnss数据

    /// 配置项
    ESKF_Options options_;
};


}  // namespace pose_fusion

#endif  // POSE_FUSSION_ESKF_HPP
