#ifndef POSE_FUSION_STATIC_IMU_INIT_H
#define POSE_FUSION_STATIC_IMU_INIT_H

#include <deque>

#include "common/imu.h"
#include "common/odom.h"
#include "common/magnet.h"
#include "common/math_utils.h"
#include "common/eigen_types.h"
#include "pose_fussion_struct.hpp"

#define Sleep(X) std::this_thread::sleep_for(chrono::milliseconds((X)))

namespace pose_fusion {

/**
 * IMU水平静止状态下初始化器
 * 使用方法：调用AddIMU, AddOdom添加数据，使用InitSuccess获取初始化是否成功
 * 成功后，使用各Get函数获取内部参数
 *
 * 初始化器在每次调用AddIMU时尝试对系统进行初始化。在有odom的场合，初始化要求odom轮速读数接近零；没有时，假设车辆初期静止。
 * 初始化器收集一段时间内的IMU读数，估计初始零偏和噪声参数，提供给ESKF或者其他滤波器
 */
class StaticIMUInit {
   public:
    /// 构造函数
    StaticIMUInit(StaticIMUInitOptions options = StaticIMUInitOptions()) : options_(options) {}

    /// 添加IMU数据
    bool AddIMU(const IMU& imu);
    /// 添加轮速数据
    bool AddOdom(const Odom& odom);
    // 添加IMU和磁力计数据
    bool AddIMUMagnet(const IMU& imu, const Magnet& magnet);

    /// 判定初始化是否成功
    bool InitSuccess() const { return init_success_; }

    /// 获取各Cov, bias, gravity
    Vec3d GetCovGyro() const { return cov_gyro_; }
    Vec3d GetCovAcce() const { return cov_acce_; }
    Vec3d GetCovMag() const { return cov_mag_; }
    Vec3d GetInitBg() const { return init_bg_; }
    Vec3d GetInitBa() const { return init_ba_; }
    Vec3d GetInitBm() const { return init_bm_; }
    Vec3d GetGravity() const { return gravity_; }
    double GetOriginMagYaw() const {return origin_mag_yaw_;}

   private:
    /// 尝试对系统初始化
    bool TryInit();

    StaticIMUInitOptions options_;                 // 选项信息
    bool init_success_ = false;       // 初始化是否成功
    Vec3d cov_gyro_ = Vec3d::Zero();  // 陀螺测量噪声协方差（初始化时评估）
    Vec3d cov_acce_ = Vec3d::Zero();  // 加计测量噪声协方差（初始化时评估）
    Vec3d cov_mag_ = Vec3d::Zero();  // 磁力计计测量噪声协方差（初始化时评估）
    Vec3d init_bg_ = Vec3d::Zero();   // 陀螺初始零偏
    Vec3d init_ba_ = Vec3d::Zero();   // 加计初始零偏
    Vec3d init_bm_ = Vec3d::Zero();   // 磁力初始零偏
    Vec3d gravity_ = Vec3d::Zero();   // 重力
    double origin_mag_yaw_ = 0.0;     // 初始磁力计指向的航向角
    bool is_static_ = false;          // 标志车辆是否静止
    std::deque<IMU> init_imu_deque_;  // IMU初始化用的数据
    std::deque<Magnet> init_mag_deque_;  // 磁力计初始化用的数据
    double current_time_ = 0.0;       // 当前时间
    double init_start_time_ = 0.0;    // 静止的初始时间
};

}  // namespace pose_fusion

#endif  // POSE_FUSION_STATIC_IMU_INIT_H
