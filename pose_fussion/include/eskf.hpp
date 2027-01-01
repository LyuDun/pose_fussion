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
 * 18维误差状态卡尔曼滤波器 (ESKF)
 * 变量顺序：p, v, R, bg, ba, grav
 */
class ESKF {
   public:
    using MotionNoiseT = Mat18d;
    using OdomNoiseT = Mat3d;
    using GnssNoiseT = Mat6d;
    using MagNoiseT = Mat3d;
    using Mat1_18d = Eigen::Matrix<double, 1, 18, Eigen::RowMajor | Eigen::DontAlign>;
    using Mat18_1d = Eigen::Matrix<double, 18, 1, Eigen::DontAlign>;

    ESKF(ESKF_Options option = ESKF_Options()) : options_(option) { BuildNoise(option); }

    /// 设置初始条件（推荐：传入完整初始姿态 init_R）
    void SetInitialConditions(const ESKF_Options& options, const Vec3d& init_bg, const Vec3d& init_ba,
                              const Vec3d& gravity, const SO3& init_R);

    /// 兼容旧接口：仅传入初始航向角 origin_mag_yaw
    void SetInitialConditions(ESKF_Options options, const Vec3d& init_bg, const Vec3d& init_ba,
                              const Vec3d& gravity = Vec3d(0, 0, -9.81), const double& origin_mag_yaw = 0.0);

    /// 使用IMU递推（中值积分 + 连续时间过程噪声 + 可选重力倾角校正）
    bool Predict(const IMU& imu);

    /// 使用重力方向观测校正横滚角与俯仰角
    bool ObserveGravity(const Vec3d& raw_acce, const Vec3d& omega);

    /// 使用车体坐标系轮速计 + NHC(vy=0, vz=0) 观测
    bool ObserveWheelSpeed(const Odom& odom, double odom_scale = 1.0);

    /// 无里程计时的弱非完整性约束 (vy=0, vz=0)
    bool ObserveNonHolonomic(double lat_noise = 0.25, double vert_noise = 0.12);

    /// 零速观测 (ZUPT)
    bool ObserveZeroVelocity();

    /// 零角速度观测 (ZARU)
    bool ObserveZeroAngularRate(const Vec3d& raw_gyro);

    /// 使用GPS位置观测（含杆臂外参、浮点解区分及异常值剔除）
    bool ObserveGps(const GNSS& gnss, const Vec3d& lever_arm = Vec3d::Zero(), bool is_float = false);

    /// 使用磁力计数据进行航向观测（含硬铁偏置补偿与倾角补偿）
    bool ObserveMag(const Mag& magnet, const Vec3d& hard_iron_bias = Vec3d::Zero(), double yaw_offset = 0.0);

    /// 使用航向角进行观测
    bool ObserveHeading(const double& heading_rad, const double& heading_noise, double max_innov_rad = M_PI);

    /// 使用SE3平移部分进行观测（兼容旧接口）
    bool ObserveSE3(const SE3& pose, double trans_noise = 0.1, double ang_noise = 1.0 * math::kDEG2RAD);

    /// accessors
    NavStatef GetNominalState() const {
        return NavStatef(current_time_, R_, p_, v_, bg_, ba_, last_gyro_unbiased_);
    }

    SE3 GetNominalSE3() const { return SE3(R_, p_); }

    SO3 GetR() const { return R_; }

    Vec3d GetBg() const { return bg_; }

    Vec3d GetBa() const { return ba_; }

    Vec3d GetLastGyroUnbiased() const { return last_gyro_unbiased_; }

    Vec3d GetWorldVelocity() const { return v_; }

    const ESKF_Options& GetOptions() const { return options_; }

    void SetX(const NavStatef& x, const Vec3d& grav) {
        current_time_ = x.timestamp_;
        R_ = x.R_;
        p_ = x.p_;
        v_ = x.v_;
        bg_ = x.bg_;
        ba_ = x.ba_;
        last_gyro_unbiased_ = x.omega_;
        g_ = grav;
        time_inited_ = true;
    }

    void SetCov(const Mat18d& cov) { cov_ = cov; }

    Vec3d GetGravity() const { return g_; }

    void GetVelocity(double& vx, double& vw) const {
        const Vec3d v_body = R_.inverse() * v_;
        vx = v_body.x();
        vw = last_gyro_unbiased_.z();
    }

   private:
    void BuildNoise(const ESKF_Options& options);

    void UpdateAndReset();

    void ProjectCov();

    template <int M>
    bool ApplyMeasurementUpdate(
        const Eigen::Matrix<double, M, 18, (M == 1 ? Eigen::RowMajor : Eigen::ColMajor) | Eigen::DontAlign>& H,
        const Eigen::Matrix<double, M, 1, Eigen::DontAlign>& innov,
        const Eigen::Matrix<double, M, M, Eigen::DontAlign>& R_mat);

   private:
    double current_time_ = 0.0;
    bool time_inited_ = false;

    /// 名义状态
    Vec3d p_ = Vec3d::Zero();
    Vec3d v_ = Vec3d::Zero();
    SO3 R_;

    Vec3d bg_ = Vec3d::Zero();
    Vec3d ba_ = Vec3d::Zero();
    Vec3d g_{0, 0, -9.81};
    double origin_mag_yaw_ = 0.0;
    Vec3d last_gyro_unbiased_ = Vec3d::Zero();

    /// 误差状态
    Vec18d dx_ = Vec18d::Zero();

    /// 协方差阵
    Mat18d cov_ = Mat18d::Identity();

    /// 噪声阵
    MotionNoiseT Q_ = MotionNoiseT::Zero();
    OdomNoiseT odom_noise_ = OdomNoiseT::Zero();
    GnssNoiseT gnss_noise_ = GnssNoiseT::Zero();
    MagNoiseT mag_noise_ = MagNoiseT::Zero();

    /// GNSS 标志与异常保护
    bool first_gnss_ = true;
    int gnss_reject_streak_ = 0;
    Vec3d last_rejected_gnss_ = Vec3d::Zero();
    double last_gnss_accept_time_ = -1e9;
    bool has_gnss_accept_time_ = false;

    /// 配置项
    ESKF_Options options_;
};

}  // namespace pose_fusion

#endif  // POSE_FUSSION_ESKF_HPP
