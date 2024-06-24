#include "pose_fussion.hpp"

namespace pose_fusion {
PoseFussion::PoseFussion(/* args */) {
    gnss_moving_average_filter_.window_size = gnss_filter_window_size_;
    odom_moving_average_filter_.window_size = odom_filter_window_size_;
}
PoseFussion::~PoseFussion() {
    //
}

void PoseFussion::IMUProcess(const IMU& imu) {
    // IMU 处理函数
    if (!imu_inited) {
        return;
    }
    if (use_gnss_ && !gnss_inited) {
        /// 等待有效的RTK数据
        return;
    }
    // imu滤波
    Vec3d filtered_imu_acc  = acc_moving_average_filter_.filter(imu.acce_);
    Vec3d filtered_imu_gyro = gyro_moving_average_filter_.filter(imu.gyro_);
    IMU filtered_imu        = imu;
    filtered_imu.acce_      = filtered_imu_acc;
    filtered_imu.gyro_      = filtered_imu_gyro;

    if (is_static_) {
        eskf.Predict(IMU(imu.timestamp_, Vec3d::Zero(), Vec3d(0, 0, 9.81)));
    } else {
        eskf.Predict(filtered_imu);
    }

    /// predict就会更新ESKF，所以此时就可以发送数据
    state_ = eskf.GetNominalState();
}
void PoseFussion::GNSSProcess(const GNSS& gnss) {
    // GNSS 处理函数
    if (!use_gnss_) {
        return;
    }
    if (!imu_inited) {
        return;
    }
    if (/*gnss.status_ != GpsStatusType::GNSS_FLOAT_SOLUTION && */ gnss.status_ != GpsStatusType::GNSS_FIXED_SOLUTION) {
        // 非固定解、浮点解
        std::cout << gnss.unix_time_ << " discard gnss type:" << static_cast<int>(gnss.status_) << std::endl;
        gnss_moving_average_filter_.clear();
        return;
    }

    pose_fusion::GNSS gnss_convert = gnss;
    if (!pose_fusion::ConvertGps2UTMOnlyTrans(gnss_convert)) {
        return;
    }
    gnss_convert.utm_pose_.translation() = gnss_convert.utm_pose_.translation() - eskf.GetR() * antenna_pos;

    /// 去掉原点
    if (!first_gnss_set) {
        origin = gnss_convert.utm_pose_.translation();
        first_gnss_set = true;
    }
    Vec3d filtered_gnss_pose = gnss_moving_average_filter_.filter(gnss_convert.utm_pose_.translation());
    gnss_convert.utm_pose_.translation() = filtered_gnss_pose;
    gnss_convert.utm_pose_.translation() -= origin;
    eskf.ObserveGps(gnss_convert);

    state_ = eskf.GetNominalState();

    gnss_inited = true;
}
void PoseFussion::OdomProcess(const Odom& odom) {
    // Odom 处理函数，本章Odom只给初始化使用
    if (!imu_inited) imu_init.AddOdom(odom);

    // 滤波
    Vec3d filtered_odom_velocity = odom_moving_average_filter_.filter(odom.velocity_);
    Odom filtered_odom           = odom;
    filtered_odom.velocity_      = filtered_odom_velocity;

    if (fabs(filtered_odom.velocity_.x()) <= 0.03 && fabs(filtered_odom.velocity_.z()) <= 0.03) {
        is_static_ = true;
        // printf("is static odomvx:%.3f odom_vw:%.3f\n", filtered_odom.velocity_.x(), filtered_odom.velocity_.z());
    } else {
        is_static_ = false;
    }
    if (!use_odom_) return;
    eskf.ObserveWheelSpeed(odom);
}
void PoseFussion::MagProcess(const Mag& magnet) {
    if (!use_mag_) {
        return;
    }
    if (!imu_inited) {
        return;
    }
    Vec3d filtered_mag = mag_moving_average_filter_.filter(magnet.mag_);
    Mag filtered_magnet = magnet;
    filtered_magnet.mag_ = filtered_mag;
    eskf.ObserveMag(filtered_magnet);
}
void PoseFussion::InitProcess(const IMU& imu, const Mag& magnet) {
    Vec3d filtered_imu_acc = acc_moving_average_filter_.filter(imu.acce_);
    IMU filtered_imu = imu;
    filtered_imu.acce_ = filtered_imu_acc;
    if (!imu_init.InitSuccess()) {
        imu_init.AddIMUMag(filtered_imu, magnet);
    } else {
        // 读取初始零偏，设置ESKF
        ESKF_Options options;
        // 噪声由初始化器估计
        // options.gyro_var_ = sqrt(imu_init.GetCovGyro()[0]);
        options.acce_var_ = sqrt(imu_init.GetCovAcce()[0]);
        eskf.SetInitialConditions(options, imu_init.GetInitBg(), imu_init.GetInitBa(), imu_init.GetGravity(), imu_init.GetOriginMagYaw());
        imu_inited = true;
        return;
    }
}
void PoseFussion::GetPose(double &x, double &y, double &z) {
    state_.GetPose(x, y, z);
}
void PoseFussion::GetRotation(double &roll, double &pitch, double &yaw) {
    state_.GetRollPitchYaw(roll, pitch, yaw);
}
void PoseFussion::GetVelocity(double &vx, double &vw) {
    state_.GetVelocity(vx, vw);
}
}  // namespace pose_fusion