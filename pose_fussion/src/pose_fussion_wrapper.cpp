#include "pose_fussion.hpp"
#include "pose_fussion_wrapper.h"

#ifdef __cplusplus
extern "C" {
#endif

double global_x, global_y, global_z, global_roll, global_pitch, global_yaw, global_vx, global_vw = 0.0;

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
    global_imu.timestamp_ = timestamp;
    global_imu.gyro_      = {gx, gy, gz};
    global_imu.acce_      = {ax, ay, az};
    global_mag.timestamp_ = timestamp;
    global_mag.mag_       = {mx, my, mz};
    static_cast<pose_fusion::PoseFussion *>(obj)->InitProcess(global_imu, global_mag);
}
extern void PoseFussion_IMUProcess(void *obj, double timestamp, double gx, double gy, double gz, double ax, double ay, double az) {
    global_imu.timestamp_ = timestamp;
    global_imu.gyro_      = {gx, gy, gz};
    global_imu.acce_      = {ax, ay, az};
    static_cast<pose_fusion::PoseFussion *>(obj)->IMUProcess(global_imu);
}
extern void PoseFussion_GNSSProcess(void *obj, double timestamp, int type, double lat, double lon, double alt) {
    global_gnss.unix_time_   = timestamp;
    global_gnss.status_      = pose_fusion::GpsStatusType(type);
    global_gnss.lat_lon_alt_ = {lat, lon, alt};
    static_cast<pose_fusion::PoseFussion *>(obj)->GNSSProcess(global_gnss);
}
extern void PoseFussion_OdomProcess(void *obj, double timestamp, double vx, double vw) {
    if (fabs(vx) > 1.0 || fabs(vw) > 1.5) return;
    global_odom.timestamp_ = timestamp;
    global_odom.velocity_  = {vx, 0.0, vw};
    static_cast<pose_fusion::PoseFussion *>(obj)->OdomProcess(global_odom);
}
extern void PoseFussion_MagProcess(void *obj, double timestamp, double mx, double my, double mz) {
    global_mag.timestamp_ = timestamp;
    global_mag.mag_       = {mx, my, mz};
    static_cast<pose_fusion::PoseFussion *>(obj)->MagProcess(global_mag);
}
extern void PoseFussion_GetPose(void *obj, double *x, double *y, double *z) {
    static_cast<pose_fusion::PoseFussion *>(obj)->GetPose(global_x, global_y, global_z);
    *x = global_x;
    *y = global_y;
    *z = global_z;
}
extern void PoseFussion_GetRotation(void *obj, double *roll, double *pitch, double *yaw) {
    static_cast<pose_fusion::PoseFussion *>(obj)->GetRotation(global_roll, global_pitch, global_yaw);
    *roll  = global_roll;
    *pitch = global_pitch;
    *yaw   = global_yaw;
}
extern void PoseFussion_GetPoseRotation(void *obj, double *x, double *y, double *z, double *roll, double *pitch, double *yaw) {
    static_cast<pose_fusion::PoseFussion *>(obj)->GetPose(global_x, global_y, global_z);
    static_cast<pose_fusion::PoseFussion *>(obj)->GetRotation(global_roll, global_pitch, global_yaw);
    *x     = global_x;
    *y     = global_y;
    *z     = global_z;
    *roll  = global_roll;
    *pitch = global_pitch;
    *yaw   = global_yaw;
}
extern void PoseFussion_GetVelocity(void *obj, double *vx, double *vw) {
    static_cast<pose_fusion::PoseFussion *>(obj)->GetVelocity(global_vx, global_vw);
    *vx = global_vx;
    *vw = global_vw;
}

#ifdef __cplusplus
}
#endif