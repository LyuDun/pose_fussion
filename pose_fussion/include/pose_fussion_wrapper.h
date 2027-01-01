#ifndef POSE_FUSSION_WRAPPER_H_
#define POSE_FUSSION_WRAPPER_H_

#ifdef __cplusplus
extern "C" {
#endif

extern void* PoseFussion_Create();
extern void PoseFussio_Destory(void* obj);
extern bool PoseFussion_IsInit(void* obj);
extern void PoseFussion_TryInit(void* obj, double timestamp, double gx, double gy, double gz,
                                double ax, double ay, double az, double mx, double my, double mz);
extern void PoseFussion_IMUProcess(void* obj, double timestamp, double gx, double gy, double gz,
                                   double ax, double ay, double az);
extern void PoseFussion_GNSSProcess(void* obj, double timestamp, int type, double lat, double lon, double alt);
extern void PoseFussion_OdomProcess(void* obj, double timestamp, double vx, double vw);
extern void PoseFussion_MagProcess(void* obj, double timestamp, double mx, double my, double mz);

extern void PoseFussion_GetPose(void* obj, double* x, double* y, double* z);
extern void PoseFussion_GetRotation(void* obj, double* roll, double* pitch, double* yaw);
extern void PoseFussion_GetPoseRotation(void* obj, double* x, double* y, double* z,
                                        double* roll, double* pitch, double* yaw);
extern void PoseFussion_GetVelocity(void* obj, double* vx, double* vw);

/* 扩展接口：局部连续位姿、传感器开关、外参、适配层与诊断 */
extern void PoseFussion_GetLocalPoseRotation(void* obj, double* x, double* y, double* z,
                                             double* roll, double* pitch, double* yaw);
extern void PoseFussion_GetLocalVelocity(void* obj, double* vx, double* vw);
extern void PoseFussion_SetSensorEnable(void* obj, bool use_gnss, bool use_mag, bool use_odom);
extern void PoseFussion_SetLeverArm(void* obj, double lx, double ly, double lz);
extern int PoseFussion_GetFusionMode(void* obj);
extern void PoseFussion_EnableRawAdapter(void* obj, bool enable, bool fix_legacy_ddmm);
extern void PoseFussion_GetDiagnostics(void* obj, double* odom_scale, double* est_imu_dt,
                                       double* gnss_xy_std, double* odom_vx_std, double* mag_std,
                                       double* max_speed, int* rtk_hdg_cnt, int* mag_disturbed);

#ifdef __cplusplus
}
#endif

#endif  // POSE_FUSSION_WRAPPER_H_
