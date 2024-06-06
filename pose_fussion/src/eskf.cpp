#include "eskf.hpp"

namespace pose_fusion {

bool ESKF::Predict(const IMU& imu) {
    // assert(imu.timestamp_ >= current_time_);
    // if (imu.timestamp_ < current_time_) {
    //     std::cout << "imu.timestamp_:" << imu.timestamp_ << "current_time_:" << current_time_ << std::endl;
    //     return false;
    // }

    double dt = imu.timestamp_ - current_time_;
    if (dt > (5 * options_.imu_dt_) || dt < 0) {
        // 时间间隔不对，可能是第一个IMU数据，没有历史信息
        // LOG(INFO) << "skip this imu because dt_ = " << dt;
        std::cout << "skip this imu because dt_ = " << dt  << " imut:" << imu.timestamp_ << std::endl;
        current_time_ = imu.timestamp_;
        return false;
    }

    // nominal state 递推
    Vec3d new_p = p_ + v_ * dt + 0.5 * (R_ * (imu.acce_ - ba_)) * dt * dt + 0.5 * g_ * dt * dt;
    Vec3d new_v = v_ + R_ * (imu.acce_ - ba_) * dt + g_ * dt;
    // SO3 new_R  = R_ * SO3::exp((imu.gyro_ - bg_) * dt);

    // 互补滤波算法
    // Mahony互补滤波更新姿态
    Vec3d gyro = imu.gyro_ - bg_;
    Vec3d accel = imu.acce_ - ba_;

    // 加速度计观测方向向量，通常使用归一化后的重力方向
    Vec3d accel_normalized = accel.normalized();
    Vec3d gravity_normalized = Vec3d(0, 0, 1);

    // Mahony滤波增益
    double kp = 1.2;
    double ki = 0.0035;

    // 计算误差是加速度计观测方向与当前姿态估计的重力方向之间的叉积
    Vec3d error = R_.matrix().transpose() * gravity_normalized.cross(accel_normalized);

    // 积分误差
    static Vec3d integral_error = Vec3d::Zero();
    integral_error += error * dt * ki;

    // 结合比例和积分反馈校正陀螺仪数据
    gyro += kp * error + integral_error;

    // 使用校正后的陀螺仪数据更新姿态
    SO3 new_R = R_ * SO3::exp(gyro * dt);

    R_ = new_R;
    v_ = new_v;
    p_ = new_p;
    // 其余状态维度不变

    // error state 递推
    // 计算运动过程雅可比矩阵 F，见(3.47)
    // F实际上是稀疏矩阵，也可以不用矩阵形式进行相乘而是写成散装形式，这里为了教学方便，使用矩阵形式
    Mat18d F = Mat18d::Identity();                                                 // 主对角线
    F.template block<3, 3>(0, 3) = Mat3d::Identity() * dt;                         // p 对 v
    F.template block<3, 3>(3, 6) = -R_.matrix() * SO3::hat(imu.acce_ - ba_) * dt;  // v对theta
    F.template block<3, 3>(3, 12) = -R_.matrix() * dt;                             // v 对 ba
    F.template block<3, 3>(3, 15) = Mat3d::Identity() * dt;                        // v 对 g
    F.template block<3, 3>(6, 6) = SO3::exp(-(imu.gyro_ - bg_) * dt).matrix();     // theta 对 theta
    F.template block<3, 3>(6, 9) = -Mat3d::Identity() * dt;                        // theta 对 bg

    // mean and cov prediction
    dx_ = F * dx_;  // 这行其实没必要算，dx_在重置之后应该为零，因此这步可以跳过，但F需要参与Cov部分计算，所以保留
    cov_ = F * cov_.eval() * F.transpose() + Q_;
    current_time_ = imu.timestamp_;
    return true;
}


bool ESKF::ObserveWheelSpeed(const Odom& odom) {
    // assert(odom.timestamp_ >= current_time_);
    // if (odom.timestamp_ < current_time_) {
    //     std::cout << "odom.timestamp_:" << odom.timestamp_ << "current_time_:" << current_time_ << std::endl;
    //     return false;
    // }
    // odom 修正以及雅可比
    // 使用三维的轮速观测，H为3x18，大部分为零
    Mat3_18d H = Mat3_18d::Zero();
    H.template block<3, 3>(0, 3) = Mat3d::Identity();

    // 卡尔曼增益
    Mat18_3d K = cov_ * H.transpose() * (H * cov_ * H.transpose() + odom_noise_).inverse();

    // velocity
    Vec3d vel_world = R_ * odom.velocity_;

    dx_ = K * (vel_world - v_);

    // update cov
    cov_ = (Mat18d::Identity() - K * H) * cov_;

    UpdateAndReset();
    return true;
}

bool ESKF::ObserveGps(const GNSS& gnss) {
    /// GNSS 观测的修正
    // assert(gnss.unix_time_ >= current_time_);
    // if (gnss.unix_time_ < current_time_) {
    //     std::cout << "gnss.unix_time_:" << gnss.unix_time_ << "current_time_:" << current_time_ << std::endl;
    //     return false;
    // }
    if (gnss.status_ != GpsStatusType::GNSS_FLOAT_SOLUTION && gnss.status_ != GpsStatusType::GNSS_FIXED_SOLUTION) {
        // 非固定解、浮点解
        std::cout << "discard gnss type:" << static_cast<int>(gnss.status_) << std::endl;
        return false;
    }

    if (first_gnss_) {
        // R_ = gnss.utm_pose_.so3();
        p_ = gnss.utm_pose_.translation();
        first_gnss_ = false;
        // current_time_ = gnss.unix_time_;
        return true;
    }

    ObserveSE3(gnss.utm_pose_, options_.gnss_pos_noise_, options_.gnss_ang_noise_);
    // current_time_ = gnss.unix_time_;

    return true;
}

// 使用磁力计数据进行观测
bool ESKF::ObserveMag(const Mag& magnet) {
    // 计算未矫正前的航向
    Vec3d normalized_mag = magnet.mag_.normalized();
    double heading_rad   = atan2(normalized_mag.x(), normalized_mag.y());
    // Vec3d corrected_mag = R_.matrix().transpose() * normalized_mag; // 将磁力计数据旋转到水平面
    // double corrected_heading_rad = WRAP_TO_PI(atan2(corrected_mag.y(), corrected_mag.x()));

    // Step 2: 获取倾斜角度
    // double roll  = R_.angleX();
    // double pitch = R_.angleY();
    double yaw   = R_.angleZ();
    // Step 3: 校正航向角
    // double corr_yaw = WRAP_TO_PI(heading_rad + roll * sin(heading_rad) * tan(pitch));
    double yaw_diff = WRAP_TO_PI(WRAP_TO_PI(heading_rad) - yaw);
    // double yaw_diff = WRAP_TO_PI(yaw - WRAP_TO_PI(heading_rad));

    std::cout << yaw << " <=> " << WRAP_TO_PI(heading_rad) << std::endl;

    // 使用磁力计观测yaw，H为3x18，大部分为零
    Mat3_18d H = Mat3_18d::Zero();
    H.template block<3, 3>(0, 6)   = Mat3d::Identity();
    // 卡尔曼增益
    Mat18_3d K = cov_ * H.transpose() * (H * cov_ * H.transpose() + mag_noise_).inverse();
    Vec3d error_ = Vec3d(0.0, 0.0, yaw_diff);
    dx_ = K * error_;
    // update cov
    cov_ = (Mat18d::Identity() - K * H) * cov_;
    UpdateAndReset();
    return true;
}

bool ESKF::ObserveSE3(const SE3& pose, double trans_noise, double ang_noise, bool update_R) {
    /// 既有旋转，也有平移
    /// 观测状态变量中的p, R，H为6x18，其余为零
    Mat6_18d H = Mat6_18d::Zero();
    H.template block<3, 3>(0, 0) = Mat3d::Identity();  // P部分
    if (update_R) H.template block<3, 3>(3, 6) = Mat3d::Identity();  // R部分（3.66)

    // 卡尔曼增益和更新过程
    Vec6d noise_vec;
    noise_vec << trans_noise, trans_noise, trans_noise, ang_noise, ang_noise, ang_noise;

    Mat6d V = noise_vec.asDiagonal();
    Mat18_6d K = cov_ * H.transpose() * (H * cov_ * H.transpose() + V).inverse();

    // 更新x和cov
    Vec6d innov = Vec6d::Zero();
    innov.template head<3>() = (pose.translation() - p_);          // 平移部分
    if (update_R)  innov.template tail<3>() = (R_.inverse() * pose.so3()).log();  // 旋转部分(3.67)

    dx_ = K * innov;
    cov_ = (Mat18d::Identity() - K * H) * cov_;

    UpdateAndReset();
    return true;
}

/**
 * 设置初始条件
 * @param options 噪声项配置
 * @param init_bg 初始零偏 陀螺
 * @param init_ba 初始零偏 加计
 * @param init_ba 初始零偏 磁力
 * @param gravity 重力
 */
void ESKF::SetInitialConditions(ESKF_Options options, const Vec3d& init_bg, const Vec3d& init_ba, const Vec3d& gravity, const double& origin_mag_yaw) {
    BuildNoise(options);
    options_ = options;
    bg_ = init_bg;
    ba_ = init_ba;
    g_ = gravity;
    origin_mag_yaw_ = origin_mag_yaw;
    cov_ = Mat18d::Identity() * 1e-4;

    Mat3d R_yaw;
    R_yaw = Eigen::AngleAxisd(origin_mag_yaw_, Eigen::Vector3d::UnitZ());
    R_    = Sophus::SO3d(R_yaw);
}

void ESKF::BuildNoise(const ESKF_Options& options) {
    double ev = options.acce_var_;
    double et = options.gyro_var_;
    double eg = options.bias_gyro_var_;
    double ea = options.bias_acce_var_;

    double ev2 = ev;  // * ev;
    double et2 = et;  // * et;
    double eg2 = eg;  // * eg;
    double ea2 = ea;  // * ea;

    // 设置过程噪声
    Q_.diagonal() << 0, 0, 0, ev2, ev2, ev2, et2, et2, et2, eg2, eg2, eg2, ea2, ea2, ea2, 0, 0, 0;

    // 设置里程计噪声
    double o2 = options_.odom_var_ * options_.odom_var_;
    odom_noise_.diagonal() << o2, o2, o2;

    // 设置磁力计噪声
    double m2 = options_.mag_noise_ * options_.mag_noise_;
    mag_noise_.diagonal() << m2, m2, m2;

    // 设置GNSS状态
    double gp2 = options.gnss_pos_noise_ * options.gnss_pos_noise_;
    double gh2 = options.gnss_height_noise_ * options.gnss_height_noise_;
    double ga2 = options.gnss_ang_noise_ * options.gnss_ang_noise_;
    gnss_noise_.diagonal() << gp2, gp2, gh2, ga2, ga2, ga2;
}

/// 更新名义状态变量，重置error state
void ESKF::UpdateAndReset() {
    p_ += dx_.template block<3, 1>(0, 0);
    v_ += dx_.template block<3, 1>(3, 0);
    R_ = R_ * SO3::exp(dx_.template block<3, 1>(6, 0));

    if (options_.update_bias_gyro_) {
        bg_ += dx_.template block<3, 1>(9, 0);
    }

    if (options_.update_bias_acce_) {
        ba_ += dx_.template block<3, 1>(12, 0);
    }

    g_ += dx_.template block<3, 1>(15, 0);

    ProjectCov();
    dx_.setZero();
}

/// 对P阵进行投影，参考式(3.63)
void ESKF::ProjectCov() {
    Mat18d J = Mat18d::Identity();
    J.template block<3, 3>(6, 6) = Mat3d::Identity() - 0.5 * SO3::hat(dx_.template block<3, 1>(6, 0));
    cov_ = J * cov_ * J.transpose();
}

}  // namespace pose_fusion