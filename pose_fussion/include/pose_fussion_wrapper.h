#ifndef POSE_FUSSION_WRAPPER_H_
#define POSE_FUSSION_WRAPPER_H_

#ifdef __cplusplus
extern "C" {
#endif

extern void *PoseFussion_Create();
extern void PoseFussio_Destory(void *obj);
extern bool PoseFussion_IsInit(void *obj);
extern void PoseFussion_TryInit(void *obj, double timestamp, double gx, double gy, double gz, double ax, double ay, double az, double mx, double my, double mz);
extern void PoseFussion_IMUProcess(void *obj, double timestamp, double gx, double gy, double gz, double ax, double ay, double az);
extern void PoseFussion_GNSSProcess(void *obj, double timestamp, int type, double lat, double lon, double alt);
extern void PoseFussion_OdomProcess(void *obj, double timestamp, double vx, double vw);
extern void PoseFussion_MagProcess(void *obj, double timestamp, double mx, double my, double mz);

extern void PoseFussion_GetPose(void *obj, double *x, double *y, double *z);
extern void PoseFussion_GetRotation(void *obj, double *roll, double *pitch, double *yaw);
extern void PoseFussion_GetPoseRotation(void *obj, double *x, double *y, double *z, double *roll, double *pitch, double *yaw);
extern void PoseFussion_GetVelocity(void *obj, double *vx, double *vw);

#ifdef __cplusplus
}
#endif

#endif // POSE_FUSSION_WRAPPER_H_