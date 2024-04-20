#include "pose_fussion.hpp"
#include "pose_fussion_wrapper.h"

#ifdef __cplusplus
extern "C" {
#endif

double global_x, global_y, global_z, global_roll, global_pitch, global_yaw = 0.0;

extern void* PoseFussion_Create() {
    return new pose_fusion::PoseFussion();
}
extern void PoseFussio_Destory(void *obj) {
    delete static_cast<pose_fusion::PoseFussion*>(obj);
}
extern bool PoseFussion_IsInit(void *obj) {
    return static_cast<pose_fusion::PoseFussion*>(obj)->IsIMUInit();
}
extern bool PoseFussion_TryInit(void *obj, double timestamp, double gx, double gy, double gz, double ax, double ay, double az, 
    double mx, double my, double mz) {
    static_cast<pose_fusion::PoseFussion *>(obj)->InitProcess(pose_fusion::IMU(timestamp, Vec3d(gx, gy, gz), Vec3d(ax, ay, az)), pose_fusion::Mag(timestamp, Vec3d(mx, my, mz)));
}
extern void PoseFussion_IMUProcess(void *obj, double timestamp, double gx, double gy, double gz, double ax, double ay, double az) {
    static_cast<pose_fusion::PoseFussion*>(obj)->IMUProcess(pose_fusion::IMU(timestamp, Vec3d(gx, gy, gz), Vec3d(ax, ay, az)));
}
extern void PoseFussion_GNSSProcess(void *obj, double timestamp, int type, double lat, double lon, double alt) {
    static_cast<pose_fusion::PoseFussion*>(obj)->GNSSProcess(pose_fusion::GNSS(timestamp, type, Vec3d(lat, lon, alt)));
}
extern void PoseFussion_OdomProcess(void *obj, double timestamp, double left_pulse, double right_pulse) {
    static_cast<pose_fusion::PoseFussion*>(obj)->OdomProcess(pose_fusion::Odom(timestamp, left_pulse, right_pulse));
}
extern void PoseFussion_MagProcess(void *obj, double timestamp, double mx, double my, double mz) {
    static_cast<pose_fusion::PoseFussion*>(obj)->MagProcess(pose_fusion::Mag(timestamp, Vec3d(mx, my, mz)));
}
extern void PoseFussion_GetPose(void *obj, double *x, double *y, double *z) {
    static_cast<pose_fusion::PoseFussion *>(obj)->GetPose(global_x, global_y, global_z);
    x = &global_x;
    y = &global_y;
    z = &global_z;
}
extern void PoseFussion_GetRotation(void *obj, double *roll, double *pitch, double *yaw) {
    static_cast<pose_fusion::PoseFussion *>(obj)->GetRotation(global_roll, global_pitch, global_yaw);
    roll = &global_roll;
    pitch = &global_pitch;
    yaw = &global_yaw;
}
extern void PoseFussion_GetPoseRotation(void *obj, double *x, double *y, double *z, double *roll, double *pitch, double *yaw) {
    static_cast<pose_fusion::PoseFussion *>(obj)->GetPose(global_x, global_y, global_z);
    static_cast<pose_fusion::PoseFussion *>(obj)->GetRotation(global_roll, global_pitch, global_yaw);
    x = &global_x;
    y = &global_y;
    z = &global_z;
    roll = &global_roll;
    pitch = &global_pitch;
    yaw = &global_yaw;
}

#ifdef __cplusplus
}
#endif