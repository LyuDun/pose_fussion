#ifndef POSE_FUSION_C_H
#define POSE_FUSION_C_H

#ifdef __cplusplus
extern "C" {
#endif

typedef struct PoseFusionHandle PoseFusionHandle;

PoseFusionHandle* pf_create(void);
void pf_destroy(PoseFusionHandle* h);
void pf_reset(PoseFusionHandle* h);

void pf_set_sensor_enable(PoseFusionHandle* h, int use_gnss, int use_mag, int use_odom);
void pf_set_lever_arm(PoseFusionHandle* h, double lx, double ly, double lz);

void pf_process_imu(PoseFusionHandle* h, double t, double gx, double gy, double gz,
                    double ax, double ay, double az);
void pf_process_odom(PoseFusionHandle* h, double t, double vx, double vw);
void pf_process_gnss(PoseFusionHandle* h, double t, int status, double lat, double lon, double alt);
void pf_process_mag(PoseFusionHandle* h, double t, double mx, double my, double mz);

void pf_get_global_pose(const PoseFusionHandle* h, double* x, double* y, double* z,
                        double* roll, double* pitch, double* yaw, double* vx, double* vw);
void pf_get_local_pose(const PoseFusionHandle* h, double* x, double* y, double* z,
                       double* roll, double* pitch, double* yaw, double* vx, double* vw);
void pf_get_diagnostics(const PoseFusionHandle* h, int* mode, int* yaw_locked,
                        double* odom_scale, double* est_imu_dt,
                        double* gnss_xy_std, double* odom_vx_std, double* mag_std,
                        double* max_speed, int* rtk_hdg_cnt, int* mag_disturbed);

#ifdef __cplusplus
}
#endif

#endif  // POSE_FUSION_C_H
