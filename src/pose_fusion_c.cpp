#include "pose_fusion/pose_fusion_c.h"
#include "pose_fusion/pose_fusion.hpp"

struct PoseFusionHandle {
    pose_fusion::PoseFusion engine;
};

static void WriteState(const pose_fusion::PoseState& s, double* x, double* y, double* z,
                       double* roll, double* pitch, double* yaw, double* vx, double* vw) {
    if (x) *x = s.p.x;
    if (y) *y = s.p.y;
    if (z) *z = s.p.z;
    double r = 0.0, p = 0.0, yw = 0.0;
    s.GetRPY(r, p, yw);
    if (roll) *roll = r;
    if (pitch) *pitch = p;
    if (yaw) *yaw = yw;
    double lvx = 0.0, lvw = 0.0;
    s.GetVelocity(lvx, lvw);
    if (vx) *vx = lvx;
    if (vw) *vw = lvw;
}

extern "C" {

PoseFusionHandle* pf_create(void) { return new PoseFusionHandle(); }

void pf_destroy(PoseFusionHandle* h) { delete h; }

void pf_reset(PoseFusionHandle* h) {
    if (h) h->engine.Reset();
}

void pf_set_sensor_enable(PoseFusionHandle* h, int use_gnss, int use_mag, int use_odom) {
    if (h) h->engine.SetSensorEnable(use_gnss != 0, use_mag != 0, use_odom != 0);
}

void pf_set_lever_arm(PoseFusionHandle* h, double lx, double ly, double lz) {
    if (h) h->engine.SetLeverArm(pose_fusion::Vec3(lx, ly, lz));
}

void pf_process_imu(PoseFusionHandle* h, double t, double gx, double gy, double gz,
                    double ax, double ay, double az) {
    if (h) h->engine.ProcessImu(pose_fusion::ImuData(t, pose_fusion::Vec3(gx, gy, gz),
                                                     pose_fusion::Vec3(ax, ay, az)));
}

void pf_process_odom(PoseFusionHandle* h, double t, double vx, double vw) {
    if (h) h->engine.ProcessOdom(pose_fusion::OdomData(t, vx, vw));
}

void pf_process_gnss(PoseFusionHandle* h, double t, int status, double lat, double lon, double alt) {
    if (h) h->engine.ProcessGnss(pose_fusion::GnssData(t, status, lat, lon, alt));
}

void pf_process_mag(PoseFusionHandle* h, double t, double mx, double my, double mz) {
    if (h) h->engine.ProcessMag(pose_fusion::MagData(t, pose_fusion::Vec3(mx, my, mz)));
}

void pf_get_global_pose(const PoseFusionHandle* h, double* x, double* y, double* z,
                        double* roll, double* pitch, double* yaw, double* vx, double* vw) {
    if (h) WriteState(h->engine.GlobalState(), x, y, z, roll, pitch, yaw, vx, vw);
}

void pf_get_local_pose(const PoseFusionHandle* h, double* x, double* y, double* z,
                       double* roll, double* pitch, double* yaw, double* vx, double* vw) {
    if (h) WriteState(h->engine.LocalState(), x, y, z, roll, pitch, yaw, vx, vw);
}

void pf_get_diagnostics(const PoseFusionHandle* h, int* mode, int* yaw_locked,
                        double* odom_scale, double* est_imu_dt,
                        double* gnss_xy_std, double* odom_vx_std, double* mag_std,
                        double* max_speed, int* rtk_hdg_cnt, int* mag_disturbed) {
    if (!h) return;
    const pose_fusion::HealthStatus st = h->engine.Health();
    if (mode) *mode = static_cast<int>(st.mode);
    if (yaw_locked) *yaw_locked = st.yaw_locked ? 1 : 0;
    if (odom_scale) *odom_scale = st.odom_scale;
    if (est_imu_dt) *est_imu_dt = st.est_imu_dt;
    if (gnss_xy_std) *gnss_xy_std = st.est_gnss_xy_std;
    if (odom_vx_std) *odom_vx_std = st.est_odom_vx_std;
    if (mag_std) *mag_std = st.est_mag_std;
    if (max_speed) *max_speed = st.observed_max_speed;
    if (rtk_hdg_cnt) *rtk_hdg_cnt = st.rtk_heading_count;
    if (mag_disturbed) *mag_disturbed = st.mag_disturbed ? 1 : 0;
}

}  // extern "C"
