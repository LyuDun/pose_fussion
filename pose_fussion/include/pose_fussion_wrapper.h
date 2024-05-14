#ifndef POSE_FUSSION_WRAPPER_H_
#define POSE_FUSSION_WRAPPER_H_

#ifdef __cplusplus
extern "C" {
#endif

extern void *PoseFussion_Create();
extern void PoseFussio_Destory(void *obj);
extern bool PoseFussion_IsInit(void *obj);
extern void PoseFussion_TryInit(void *obj, float timestamp, float gx, float gy, float gz, float ax, float ay, float az, float mx, float my, float mz);
extern void PoseFussion_IMUProcess(void *obj, float timestamp, float gx, float gy, float gz, float ax, float ay, float az);
extern void PoseFussion_GNSSProcess(void *obj, float timestamp, int type, double lat, double lon, double alt);
extern void PoseFussion_OdomProcess(void *obj, float timestamp, float left_pulse, float right_pulse);
extern void PoseFussion_MagProcess(void *obj, float timestamp, float mx, float my, float mz);

extern void PoseFussion_GetPose(void *obj, float *x, float *y, float *z);
extern void PoseFussion_GetRotation(void *obj, float *roll, float *pitch, float *yaw);
extern void PoseFussion_GetPoseRotation(void *obj, float *x, float *y, float *z, float *roll, float *pitch, float *yaw);

#ifdef __cplusplus
}
#endif

#endif // POSE_FUSSION_WRAPPER_H_