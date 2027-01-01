#include "pose_fussion.hpp"
#include "pose_fussion_wrapper.h"

#include <cmath>

#ifdef __cplusplus
extern "C" {
#endif

extern void* PoseFussion_Create() {
    return new pose_fusion::PoseFussion();
}

extern void PoseFussio_Destory(void* obj) {
    if (!obj) {
        return;
    }
    delete static_cast<pose_fusion::PoseFussion*>(obj);
}

extern bool PoseFussion_IsInit(void* obj) {
    if (!obj) {
        return false;
    }
    return static_cast<pose_fusion::PoseFussion*>(obj)->IsIMUInit();
}

extern void PoseFussion_TryInit(void* obj, double timestamp, double gx, double gy, double gz,
                                double ax, double ay, double az, double mx, double my, double mz) {
    if (!obj) {
        return;
    }
    pose_fusion::IMU imu(timestamp, Vec3d(gx, gy, gz), Vec3d(ax, ay, az));
    pose_fusion::Mag mag(timestamp, Vec3d(mx, my, mz));
    static_cast<pose_fusion::PoseFussion*>(obj)->InitProcess(imu, mag);
}

extern void PoseFussion_IMUProcess(void* obj, double timestamp, double gx, double gy, double gz,
                                   double ax, double ay, double az) {
    if (!obj) {
        return;
    }
    pose_fusion::IMU imu(timestamp, Vec3d(gx, gy, gz), Vec3d(ax, ay, az));
    static_cast<pose_fusion::PoseFussion*>(obj)->IMUProcess(imu);
}

extern void PoseFussion_GNSSProcess(void* obj, double timestamp, int type, double lat, double lon, double alt) {
    if (!obj) {
        return;
    }
    pose_fusion::GNSS gnss(timestamp, type, Vec3d(lat, lon, alt));
    static_cast<pose_fusion::PoseFussion*>(obj)->GNSSProcess(gnss);
}

extern void PoseFussion_OdomProcess(void* obj, double timestamp, double vx, double vw) {
    if (!obj) {
        return;
    }
    if (std::fabs(vx) > 5.0 || std::fabs(vw) > 5.0) {
        return;
    }
    pose_fusion::Odom odom(timestamp, vx, vw);
    static_cast<pose_fusion::PoseFussion*>(obj)->OdomProcess(odom);
}

extern void PoseFussion_MagProcess(void* obj, double timestamp, double mx, double my, double mz) {
    if (!obj) {
        return;
    }
    pose_fusion::Mag mag(timestamp, Vec3d(mx, my, mz));
    static_cast<pose_fusion::PoseFussion*>(obj)->MagProcess(mag);
}

extern void PoseFussion_GetPose(void* obj, double* x, double* y, double* z) {
    if (!obj || !x || !y || !z) {
        return;
    }
    double lx = 0.0, ly = 0.0, lz = 0.0;
    static_cast<pose_fusion::PoseFussion*>(obj)->GetPose(lx, ly, lz);
    *x = lx;
    *y = ly;
    *z = lz;
}

extern void PoseFussion_GetRotation(void* obj, double* roll, double* pitch, double* yaw) {
    if (!obj || !roll || !pitch || !yaw) {
        return;
    }
    double lr = 0.0, lp = 0.0, ly = 0.0;
    static_cast<pose_fusion::PoseFussion*>(obj)->GetRotation(lr, lp, ly);
    *roll = lr;
    *pitch = lp;
    *yaw = ly;
}

extern void PoseFussion_GetPoseRotation(void* obj, double* x, double* y, double* z,
                                        double* roll, double* pitch, double* yaw) {
    if (!obj || !x || !y || !z || !roll || !pitch || !yaw) {
        return;
    }
    double lx = 0.0, ly = 0.0, lz = 0.0;
    double lr = 0.0, lp = 0.0, lyaw = 0.0;
    auto* pf = static_cast<pose_fusion::PoseFussion*>(obj);
    pf->GetPose(lx, ly, lz);
    pf->GetRotation(lr, lp, lyaw);
    *x = lx;
    *y = ly;
    *z = lz;
    *roll = lr;
    *pitch = lp;
    *yaw = lyaw;
}

extern void PoseFussion_GetVelocity(void* obj, double* vx, double* vw) {
    if (!obj || !vx || !vw) {
        return;
    }
    double lvx = 0.0, lvw = 0.0;
    static_cast<pose_fusion::PoseFussion*>(obj)->GetVelocity(lvx, lvw);
    *vx = lvx;
    *vw = lvw;
}

extern void PoseFussion_GetLocalPoseRotation(void* obj, double* x, double* y, double* z,
                                             double* roll, double* pitch, double* yaw) {
    if (!obj || !x || !y || !z || !roll || !pitch || !yaw) {
        return;
    }
    double lx = 0.0, ly = 0.0, lz = 0.0;
    double lr = 0.0, lp = 0.0, lyaw = 0.0;
    auto* pf = static_cast<pose_fusion::PoseFussion*>(obj);
    pf->GetLocalPose(lx, ly, lz);
    pf->GetLocalRotation(lr, lp, lyaw);
    *x = lx;
    *y = ly;
    *z = lz;
    *roll = lr;
    *pitch = lp;
    *yaw = lyaw;
}

extern void PoseFussion_GetLocalVelocity(void* obj, double* vx, double* vw) {
    if (!obj || !vx || !vw) {
        return;
    }
    double lvx = 0.0, lvw = 0.0;
    static_cast<pose_fusion::PoseFussion*>(obj)->GetLocalVelocity(lvx, lvw);
    *vx = lvx;
    *vw = lvw;
}

extern void PoseFussion_SetSensorEnable(void* obj, bool use_gnss, bool use_mag, bool use_odom) {
    if (!obj) {
        return;
    }
    auto* pf = static_cast<pose_fusion::PoseFussion*>(obj);
    pf->SetUseGnss(use_gnss);
    pf->SetUseMag(use_mag);
    pf->SetUseOdom(use_odom);
}

extern void PoseFussion_SetLeverArm(void* obj, double lx, double ly, double lz) {
    if (!obj) {
        return;
    }
    static_cast<pose_fusion::PoseFussion*>(obj)->SetLeverArm(Vec3d(lx, ly, lz));
}

extern int PoseFussion_GetFusionMode(void* obj) {
    if (!obj) {
        return 0;
    }
    return static_cast<int>(static_cast<pose_fusion::PoseFussion*>(obj)->GetFusionMode());
}

extern void PoseFussion_EnableRawAdapter(void* obj, bool enable, bool fix_legacy_ddmm) {
    if (!obj) {
        return;
    }
    static_cast<pose_fusion::PoseFussion*>(obj)->EnableRawDataAdapter(enable, fix_legacy_ddmm);
}

extern void PoseFussion_GetDiagnostics(void* obj, double* odom_scale, double* est_imu_dt,
                                       double* gnss_xy_std, double* odom_vx_std, double* mag_std,
                                       double* max_speed, int* rtk_hdg_cnt, int* mag_disturbed) {
    if (!obj) {
        return;
    }
    const auto st = static_cast<pose_fusion::PoseFussion*>(obj)->GetSensorHealth();
    if (odom_scale) *odom_scale = st.odom_scale;
    if (est_imu_dt) *est_imu_dt = st.est_imu_dt;
    if (gnss_xy_std) *gnss_xy_std = st.est_gnss_xy_std;
    if (odom_vx_std) *odom_vx_std = st.est_odom_vx_std;
    if (mag_std) *mag_std = st.est_mag_std;
    if (max_speed) *max_speed = st.observed_max_speed;
    if (rtk_hdg_cnt) *rtk_hdg_cnt = st.rtk_heading_count;
    if (mag_disturbed) *mag_disturbed = st.mag_disturbed ? 1 : 0;
}

#ifdef __cplusplus
}
#endif
