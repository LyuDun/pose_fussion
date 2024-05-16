#include "pose_fussion.hpp"
#include "pose_fussion_wrapper.h"

#ifdef __cplusplus
extern "C" {
#endif

float global_x, global_y, global_z, global_roll, global_pitch, global_yaw = 0.0;

pose_fusion::IMU global_imu;
pose_fusion::Mag global_mag;
pose_fusion::GNSS global_gnss;
pose_fusion::Odom global_odom;

extern void *PoseFussion_Create() {
    return new pose_fusion::PoseFussion();
}
extern void PoseFussio_Destory(void *obj) {
    delete static_cast<pose_fusion::PoseFussion *>(obj);
}
extern bool PoseFussion_IsInit(void *obj) {
    return static_cast<pose_fusion::PoseFussion *>(obj)->IsIMUInit();
}
extern void PoseFussion_TryInit(void *obj, double timestamp, double gx, double gy, double gz, double ax, double ay, double az, double mx, double my, double mz) {
    global_imu.timestamp_ = static_cast<float>(timestamp);
    global_imu.gyro_      = {static_cast<float>(gx), static_cast<float>(gy), static_cast<float>(gz)};
    global_imu.acce_      = {static_cast<float>(ax), static_cast<float>(ay), static_cast<float>(az)};
    global_mag.timestamp_ = static_cast<float>(timestamp);
    global_mag.mag_       = {static_cast<float>(mx), static_cast<float>(my), static_cast<float>(mz)};
    static_cast<pose_fusion::PoseFussion *>(obj)->InitProcess(global_imu, global_mag);
}
extern void PoseFussion_IMUProcess(void *obj, double timestamp, double gx, double gy, double gz, double ax, double ay, double az) {
    global_imu.timestamp_ = static_cast<float>(timestamp);
    global_imu.gyro_      = {static_cast<float>(gx), static_cast<float>(gy), static_cast<float>(gz)};
    global_imu.acce_      = {static_cast<float>(ax), static_cast<float>(ay), static_cast<float>(az)};
    static_cast<pose_fusion::PoseFussion *>(obj)->IMUProcess(global_imu);
}
extern void PoseFussion_GNSSProcess(void *obj, double timestamp, int type, double lat, double lon, double alt) {
    global_gnss.unix_time_   = static_cast<float>(timestamp);
    global_gnss.status_      = pose_fusion::GpsStatusType(type);
    global_gnss.lat_lon_alt_ = {lat, lon, alt};
    static_cast<pose_fusion::PoseFussion *>(obj)->GNSSProcess(global_gnss);
}
extern void PoseFussion_OdomProcess(void *obj, double timestamp, double left_pulse, double right_pulse) {
    global_odom.timestamp_   = static_cast<float>(timestamp);
    global_odom.left_pulse_  = static_cast<float>(left_pulse);
    global_odom.right_pulse_ = static_cast<float>(right_pulse);
    static_cast<pose_fusion::PoseFussion *>(obj)->OdomProcess(global_odom);
}
extern void PoseFussion_MagProcess(void *obj, double timestamp, double mx, double my, double mz) {
    global_mag.timestamp_ = static_cast<float>(timestamp);
    global_mag.mag_       = {static_cast<float>(mx), static_cast<float>(my), static_cast<float>(mz)};
    static_cast<pose_fusion::PoseFussion *>(obj)->MagProcess(global_mag);
}
extern void PoseFussion_GetPose(void *obj, double *x, double *y, double *z) {
    static_cast<pose_fusion::PoseFussion *>(obj)->GetPose(global_x, global_y, global_z);
    *x = static_cast<double>(global_x);
    *y = static_cast<double>(global_y);
    *z = static_cast<double>(global_z);
}
extern void PoseFussion_GetRotation(void *obj, double *roll, double *pitch, double *yaw) {
    static_cast<pose_fusion::PoseFussion *>(obj)->GetRotation(global_roll, global_pitch, global_yaw);
    *roll  = static_cast<double>(global_roll);
    *pitch = static_cast<double>(global_pitch);
    *yaw   = static_cast<double>(global_yaw);
}
extern void PoseFussion_GetPoseRotation(void *obj, double *x, double *y, double *z, double *roll, double *pitch, double *yaw) {
    static_cast<pose_fusion::PoseFussion *>(obj)->GetPose(global_x, global_y, global_z);
    static_cast<pose_fusion::PoseFussion *>(obj)->GetRotation(global_roll, global_pitch, global_yaw);
    *x     = static_cast<double>(global_x);
    *y     = static_cast<double>(global_y);
    *z     = static_cast<double>(global_z);
    *roll  = static_cast<double>(global_roll);
    *pitch = static_cast<double>(global_pitch);
    *yaw   = static_cast<double>(global_yaw);
}

#ifdef __cplusplus
}
#endif