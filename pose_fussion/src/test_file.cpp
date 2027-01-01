#include <cmath>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <limits>
#include <sstream>
#include <string>
#include <vector>

#include "common/math_utils.h"
#include "pose_fussion_wrapper.h"

int main(int argc, char** argv) {
    std::vector<std::string> pos_args;
    bool use_gnss = true;
    bool use_mag = true;
    bool use_odom = true;
    bool raw_adapter = false;
    bool fix_legacy_ddmm = false;
    bool custom_lever = false;
    double lever_x = -0.05, lever_y = 0.14, lever_z = 0.0;
    double odom_scale_inject = 1.0;

    bool has_blackout = false;
    double blackout_t0 = 0.0, blackout_t1 = 0.0;

    bool has_gnss_spike = false;
    double spike_t = 0.0, spike_dlat_deg = 0.0;
    bool spike_fired = false;

    bool has_mag_disturb = false;
    double mag_dist_t0 = 0.0, mag_dist_t1 = 0.0, mag_dist_deg = 0.0;

    bool has_gnss_drift = false;
    double drift_t0 = 0.0, drift_t1 = 0.0, drift_ve = 0.0, drift_vn = 0.0;

    bool has_gnss_multipath = false;
    double mp_t0 = 0.0, mp_t1 = 0.0, mp_amp = 0.0;

    std::string local_out_path;

    for (int i = 1; i < argc; ++i) {
        std::string arg = argv[i];
        if (arg == "--no-gnss") {
            use_gnss = false;
        } else if (arg == "--no-mag") {
            use_mag = false;
        } else if (arg == "--no-odom") {
            use_odom = false;
        } else if (arg == "--raw-adapter") {
            raw_adapter = true;
            fix_legacy_ddmm = true;
        } else if (arg == "--lever-arm" && i + 3 < argc) {
            custom_lever = true;
            lever_x = std::atof(argv[++i]);
            lever_y = std::atof(argv[++i]);
            lever_z = std::atof(argv[++i]);
        } else if (arg == "--scale-odom" && i + 1 < argc) {
            odom_scale_inject = std::atof(argv[++i]);
        } else if (arg == "--gnss-blackout" && i + 2 < argc) {
            has_blackout = true;
            blackout_t0 = std::atof(argv[++i]);
            blackout_t1 = std::atof(argv[++i]);
        } else if (arg == "--inject-gnss-spike" && i + 2 < argc) {
            has_gnss_spike = true;
            spike_t = std::atof(argv[++i]);
            spike_dlat_deg = std::atof(argv[++i]);
        } else if (arg == "--inject-mag-disturb" && i + 3 < argc) {
            has_mag_disturb = true;
            mag_dist_t0 = std::atof(argv[++i]);
            mag_dist_t1 = std::atof(argv[++i]);
            mag_dist_deg = std::atof(argv[++i]);
        } else if (arg == "--inject-gnss-drift" && i + 4 < argc) {
            has_gnss_drift = true;
            drift_t0 = std::atof(argv[++i]);
            drift_t1 = std::atof(argv[++i]);
            drift_ve = std::atof(argv[++i]);
            drift_vn = std::atof(argv[++i]);
        } else if (arg == "--inject-gnss-multipath" && i + 3 < argc) {
            has_gnss_multipath = true;
            mp_t0 = std::atof(argv[++i]);
            mp_t1 = std::atof(argv[++i]);
            mp_amp = std::atof(argv[++i]);
        } else if (arg == "--local-out" && i + 1 < argc) {
            local_out_path = argv[++i];
        } else {
            pos_args.push_back(arg);
        }
    }

    const std::string in_path = (pos_args.size() >= 1) ? pos_args[0] : "../../data_clean/6-25-2.txt";
    const std::string out_path = (pos_args.size() >= 2) ? pos_args[1] : "../../data/6-25-2out.txt";

    std::cout << "\r\n pose_fussion start: " << in_path << " -> " << out_path << "\r\n" << std::endl;

    std::ifstream fin(in_path);
    if (!fin) {
        std::cout << "未能找到文件: " << in_path << std::endl;
        return -1;
    }

    std::ofstream fout(out_path);
    if (!fout) {
        std::cout << "无法打开输出文件: " << out_path << std::endl;
        return -1;
    }

    std::ofstream flocal;
    if (!local_out_path.empty()) {
        flocal.open(local_out_path);
    }

    void* pf = PoseFussion_Create();
    PoseFussion_SetSensorEnable(pf, use_gnss, use_mag, use_odom);
    if (custom_lever) {
        PoseFussion_SetLeverArm(pf, lever_x, lever_y, lever_z);
    }
    if (raw_adapter) {
        PoseFussion_EnableRawAdapter(pf, true, fix_legacy_ddmm);
    }

    int gnss_type = 0;
    double time = 0.0, gx = 0.0, gy = 0.0, gz = 0.0, ax = 0.0, ay = 0.0, az = 0.0;
    double mx = 0.0, my = 0.0, mz = 0.0, odom_vx = 0.0, odom_vw = 0.0;
    double lat = 0.0, lon = 0.0, alt = 0.0;
    double x = 0.0, y = 0.0, z = 0.0, roll = 0.0, pitch = 0.0, yaw = 0.0, vx = 0.0, vw = 0.0;

    double max_x = -std::numeric_limits<double>::max();
    double max_y = -std::numeric_limits<double>::max();
    double min_x = std::numeric_limits<double>::max();
    double min_y = std::numeric_limits<double>::max();

    bool get_first_mag = false;
    double last_mx = 0.0, last_my = 0.0, last_mz = 0.0;

    std::string line;
    while (std::getline(fin, line)) {
        if (line.empty() || line[0] == '#') {
            continue;
        }

        std::stringstream ss(line);
        std::string data_type;
        if (!(ss >> data_type)) {
            continue;
        }

        if (PoseFussion_IsInit(pf)) {
            if (data_type == "IMU") {
                if (ss >> time >> gx >> gy >> gz >> ax >> ay >> az) {
                    PoseFussion_IMUProcess(pf, time, gx, gy, gz, ax, ay, az);
                }
            } else if (data_type == "ODOM" || data_type == "Odom") {
                if (ss >> time >> odom_vx >> odom_vw) {
                    PoseFussion_OdomProcess(pf, time, odom_vx * odom_scale_inject, odom_vw);
                }
            } else if (data_type == "GNSS") {
                if (ss >> time >> gnss_type >> lat >> lon >> alt) {
                    if (has_blackout && time >= blackout_t0 && time <= blackout_t1) {
                        // 模拟 RTK 失锁静默
                    } else {
                        if (has_gnss_spike && !spike_fired && time >= spike_t) {
                            lat += spike_dlat_deg;
                            spike_fired = true;
                        }
                        if (has_gnss_drift && time >= drift_t0 && time <= drift_t1) {
                            const double elapsed = time - drift_t0;
                            const double de = drift_ve * elapsed;
                            const double dn = drift_vn * elapsed;
                            const double lat_rad = lat * pose_fusion::math::kDEG2RAD;
                            lat += dn / 111194.9266;
                            lon += de / (111194.9266 * std::max(0.1, std::cos(lat_rad)));
                        }
                        if (has_gnss_multipath && time >= mp_t0 && time <= mp_t1) {
                            const double phase = time - mp_t0;
                            const double de = mp_amp * std::sin(2.0 * M_PI * phase / 4.0);
                            const double dn = mp_amp * std::cos(2.0 * M_PI * phase / 5.5);
                            const double lat_rad = lat * pose_fusion::math::kDEG2RAD;
                            lat += dn / 111194.9266;
                            lon += de / (111194.9266 * std::max(0.1, std::cos(lat_rad)));
                        }
                        PoseFussion_GNSSProcess(pf, time, gnss_type, lat, lon, alt);
                    }
                }
            } else if (data_type == "MAG") {
                if (ss >> time >> mx >> my >> mz) {
                    if (has_mag_disturb && time >= mag_dist_t0 && time <= mag_dist_t1) {
                        const double ang = mag_dist_deg * pose_fusion::math::kDEG2RAD;
                        const double c = std::cos(ang), s = std::sin(ang);
                        const double rmx = c * mx - s * my;
                        const double rmy = s * mx + c * my;
                        mx = rmx * 1.4;
                        my = rmy * 1.4;
                    }
                    PoseFussion_MagProcess(pf, time, mx, my, mz);
                }
            }
        } else {
            if (data_type == "IMU") {
                if (ss >> time >> gx >> gy >> gz >> ax >> ay >> az) {
                    if (!use_mag) {
                        PoseFussion_TryInit(pf, time, gx, gy, gz, ax, ay, az, 0.0, 0.0, 0.0);
                    } else if (get_first_mag) {
                        PoseFussion_TryInit(pf, time, gx, gy, gz, ax, ay, az, last_mx, last_my, last_mz);
                    } else {
                        PoseFussion_TryInit(pf, time, gx, gy, gz, ax, ay, az, 0.0, 0.0, 0.0);
                    }
                }
            } else if (data_type == "MAG") {
                if (ss >> time >> mx >> my >> mz) {
                    last_mx = mx;
                    last_my = my;
                    last_mz = mz;
                    get_first_mag = true;
                }
            } else if (data_type == "ODOM" || data_type == "Odom") {
                if (ss >> time >> odom_vx >> odom_vw) {
                    PoseFussion_OdomProcess(pf, time, odom_vx * odom_scale_inject, odom_vw);
                }
            }
        }

        PoseFussion_GetPoseRotation(pf, &x, &y, &z, &roll, &pitch, &yaw);
        PoseFussion_GetVelocity(pf, &vx, &vw);
        fout << x << " " << y << " " << z << " " << roll << " " << pitch << " " << yaw << " " << vx << " " << vw << "\n";

        if (flocal.is_open()) {
            double lx = 0.0, ly = 0.0, lz = 0.0, lr = 0.0, lp = 0.0, lyaw = 0.0, lvx = 0.0, lvw = 0.0;
            PoseFussion_GetLocalPoseRotation(pf, &lx, &ly, &lz, &lr, &lp, &lyaw);
            PoseFussion_GetLocalVelocity(pf, &lvx, &lvw);
            flocal << lx << " " << ly << " " << lz << " " << lr << " " << lp << " " << lyaw << " " << lvx << " " << lvw << "\n";
        }

        if (x > max_x) max_x = x;
        if (x < min_x) min_x = x;
        if (y > max_y) max_y = y;
        if (y < min_y) min_y = y;
    }

    double odom_scale = 1.0, est_dt = 0.0, gnss_std = 0.0, odom_std = 0.0, mag_std = 0.0, max_spd = 0.0;
    int rtk_hdg_cnt = 0, mag_dist = 0;
    PoseFussion_GetDiagnostics(pf, &odom_scale, &est_dt, &gnss_std, &odom_std, &mag_std,
                               &max_spd, &rtk_hdg_cnt, &mag_dist);
    const int final_mode = PoseFussion_GetFusionMode(pf);

    if (fout.is_open()) fout.close();
    if (flocal.is_open()) flocal.close();
    PoseFussio_Destory(pf);

    std::cout << "\r\n pose_fussion stop \r\n" << std::endl;
    printf("x:% .3f y:% .3f z:% .3f yaw:% .3f vx:% .3f vw:% .3f\n", x, y, z, yaw, vx, vw);
    printf("max_x:% .3f min_x:% .3f max_y:% .3f min_y:% .3f\n", max_x, min_x, max_y, min_y);
    printf("diag mode=%d dt=%.4fs odom_scale=%.3f gnss_std=%.3fm odom_std=%.3fm/s mag_std=%.3frad max_spd=%.2fm/s rtk_hdg=%d mag_dist=%d\n",
           final_mode, est_dt, odom_scale, gnss_std, odom_std, mag_std, max_spd, rtk_hdg_cnt, mag_dist);
    return 0;
}
