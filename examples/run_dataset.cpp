#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <fstream>
#include <iostream>
#include <limits>
#include <string>
#include <vector>

#include "pose_fusion/pose_fusion.hpp"

static bool EndsWithCsv(const std::string& p) {
    return p.size() >= 4 && p.compare(p.size() - 4, 4, ".csv") == 0;
}

static bool ParseCsvOptionalDouble(const char* p, const char** next_out, double& out) {
    if (!p) {
        if (next_out) *next_out = nullptr;
        return false;
    }
    const char* end = p;
    while (*end != '\0' && *end != ',' && *end != '\r' && *end != '\n') ++end;
    if (next_out) *next_out = (*end == ',') ? (end + 1) : end;

    while (p < end && (*p == ' ' || *p == '\t')) ++p;
    const char* tok_end = end;
    while (tok_end > p && (tok_end[-1] == ' ' || tok_end[-1] == '\t')) --tok_end;
    if (p == tok_end) return false;

    std::string tok(p, static_cast<size_t>(tok_end - p));
    char* parse_end = nullptr;
    const double val = std::strtod(tok.c_str(), &parse_end);
    if (parse_end != tok.c_str() + tok.size() || !std::isfinite(val)) return false;
    out = val;
    return true;
}

int main(int argc, char** argv) {
    std::vector<std::string> pos_args;
    pose_fusion::Config cfg;

    bool bench_mode = false;
    double odom_scale_inject = 1.0;
    double skip_sec = 0.0;
    double bias_gx = 0.0, bias_gy = 0.0, bias_gz = 0.0;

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

    bool has_wheel_slip = false;
    double slip_t0 = 0.0, slip_t1 = 0.0, slip_vx_add = 0.0, slip_vw_add = 0.0;

    bool has_wheel_lock = false;
    double lock_t0 = 0.0, lock_t1 = 0.0;

    bool has_inj_delay = false;
    double inj_delay_sec = 0.0;
    struct DelayedGnssRec {
        double t;
        int st;
        double lat, lon, alt;
        bool has_vel = false;
        pose_fusion::Vec3 vel_enu;
    };
    std::deque<DelayedGnssRec> gnss_delay_q;

    bool has_inj_mount_yaw = false;
    double inj_mount_yaw_rad = 0.0;

    bool has_inj_shock = false;
    double shock_t0 = 0.0, shock_t1 = 0.0;

    bool use_csv_gnss_vel = true;
    bool sim_gnss_vel = false;
    bool has_clean_gnss_prev = false;
    double clean_gnss_prev_t = 0.0;
    double clean_gnss_prev_lat = 0.0;
    double clean_gnss_prev_lon = 0.0;

    std::string local_out_path;

    for (int i = 1; i < argc; ++i) {
        const std::string arg = argv[i];
        if (arg == "--bench") {
            bench_mode = true;
        } else if (arg == "--no-gnss") {
            cfg.use_gnss = false;
        } else if (arg == "--no-mag") {
            cfg.use_mag = false;
        } else if (arg == "--no-odom") {
            cfg.use_odom = false;
        } else if (arg == "--no-auto-calib") {
            cfg.auto_calibrate_lever_arm = false;
            cfg.auto_calibrate_imu_noise = false;
        } else if (arg == "--lever-arm" && i + 3 < argc) {
            cfg.gnss_lever_arm.x = std::atof(argv[++i]);
            cfg.gnss_lever_arm.y = std::atof(argv[++i]);
            cfg.gnss_lever_arm.z = std::atof(argv[++i]);
        } else if (arg == "--scale-odom" && i + 1 < argc) {
            odom_scale_inject = std::atof(argv[++i]);
        } else if (arg == "--skip-sec" && i + 1 < argc) {
            skip_sec = std::atof(argv[++i]);
        } else if (arg == "--inject-gyro-bias" && i + 3 < argc) {
            bias_gx = std::atof(argv[++i]);
            bias_gy = std::atof(argv[++i]);
            bias_gz = std::atof(argv[++i]);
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
        } else if (arg == "--inject-wheel-slip" && i + 4 < argc) {
            has_wheel_slip = true;
            slip_t0 = std::atof(argv[++i]);
            slip_t1 = std::atof(argv[++i]);
            slip_vx_add = std::atof(argv[++i]);
            slip_vw_add = std::atof(argv[++i]);
        } else if (arg == "--inject-wheel-lock" && i + 2 < argc) {
            has_wheel_lock = true;
            lock_t0 = std::atof(argv[++i]);
            lock_t1 = std::atof(argv[++i]);
        } else if (arg == "--gnss-delay" && i + 1 < argc) {
            cfg.gnss_delay_sec = std::atof(argv[++i]);
        } else if (arg == "--auto-gnss-delay") {
            cfg.auto_calibrate_gnss_delay = true;
        } else if (arg == "--imu-mount-yaw" && i + 1 < argc) {
            cfg.imu_mount_yaw_rad = std::atof(argv[++i]) * pose_fusion::kDeg2Rad;
        } else if (arg == "--inject-gnss-delay" && i + 1 < argc) {
            has_inj_delay = true;
            inj_delay_sec = std::atof(argv[++i]);
        } else if (arg == "--inject-imu-mount-yaw" && i + 1 < argc) {
            has_inj_mount_yaw = true;
            inj_mount_yaw_rad = std::atof(argv[++i]) * pose_fusion::kDeg2Rad;
        } else if (arg == "--inject-imu-shock" && i + 2 < argc) {
            has_inj_shock = true;
            shock_t0 = std::atof(argv[++i]);
            shock_t1 = std::atof(argv[++i]);
        } else if (arg == "--sim-gnss-vel") {
            sim_gnss_vel = true;
        } else if (arg == "--no-gnss-vel") {
            use_csv_gnss_vel = false;
        } else if (arg == "--local-out" && i + 1 < argc) {
            local_out_path = argv[++i];
        } else {
            pos_args.push_back(arg);
        }
    }

    const std::string in_path = (pos_args.size() >= 1) ? pos_args[0] : "data/rtk_mower/6-25-2.csv";
    const std::string out_path = (pos_args.size() >= 2) ? pos_args[1] : "output/6-25-2_out.csv";
    const bool out_csv = EndsWithCsv(out_path);
    const bool local_csv = EndsWithCsv(local_out_path);

    std::FILE* fin = std::fopen(in_path.c_str(), "r");
    if (!fin) {
        std::cerr << "Cannot open input: " << in_path << "\n";
        return -1;
    }

    std::FILE* fout = nullptr;
    std::FILE* flocal = nullptr;
    if (!bench_mode) {
        fout = std::fopen(out_path.c_str(), "w");
        if (!fout) {
            std::fclose(fin);
            std::cerr << "Cannot open output: " << out_path << "\n";
            return -1;
        }
        if (out_csv) std::fprintf(fout, "x,y,z,roll,pitch,yaw,vx,vw\n");
        if (!local_out_path.empty()) {
            flocal = std::fopen(local_out_path.c_str(), "w");
            if (flocal && local_csv) std::fprintf(flocal, "x,y,z,roll,pitch,yaw,vx,vw\n");
        }
    }

    pose_fusion::PoseFusion engine(cfg);

    bool has_t0 = false;
    double t_first = 0.0, t_last = 0.0;
    double max_x = -std::numeric_limits<double>::max();
    double max_y = -std::numeric_limits<double>::max();
    double min_x = std::numeric_limits<double>::max();
    double min_y = std::numeric_limits<double>::max();

    long n_imu = 0, n_odom = 0, n_gnss = 0, n_mag = 0;
    double algo_ns = 0.0;

    char line[512];
    double x = 0.0, y = 0.0, z = 0.0, roll = 0.0, pitch = 0.0, yaw = 0.0, vx = 0.0, vw = 0.0;

    while (std::fgets(line, sizeof(line), fin)) {
        if (line[0] == '\0' || line[0] == '\n' || line[0] == '\r' || line[0] == '#' ||
            std::strncmp(line, "type,", 5) == 0) {
            continue;
        }

        double t = 0.0;
        bool parsed_row = false;
        if (std::strncmp(line, "IMU,", 4) == 0 || std::strncmp(line, "IMU ", 4) == 0) {
            const bool is_csv = (line[3] == ',');
            double gx, gy, gz, ax, ay, az;
            const char* fmt = is_csv ? "%lf,%lf,%lf,%lf,%lf,%lf,%lf" : "%lf %lf %lf %lf %lf %lf %lf";
            if (std::sscanf(line + 4, fmt, &t, &gx, &gy, &gz, &ax, &ay, &az) == 7) {
                parsed_row = true;
                if (!has_t0) { t_first = t; has_t0 = true; }
                t_last = t;
                if (t >= t_first + skip_sec) {
                    pose_fusion::Vec3 gvec(gx + bias_gx, gy + bias_gy, gz + bias_gz);
                    pose_fusion::Vec3 avec(ax, ay, az);
                    if (has_inj_mount_yaw) {
                        const pose_fusion::SO3 R_mb = pose_fusion::SO3::RotZ(-inj_mount_yaw_rad);
                        gvec = R_mb * gvec;
                        avec = R_mb * avec;
                    }
                    if (has_inj_shock && t >= shock_t0 && t <= shock_t1) {
                        avec.x += 90.0;
                    }
                    const pose_fusion::ImuData d(t, gvec, avec);
                    if (bench_mode) {
                        const auto t0 = std::chrono::steady_clock::now();
                        engine.ProcessImu(d);
                        algo_ns += std::chrono::duration<double, std::nano>(
                                       std::chrono::steady_clock::now() - t0).count();
                    } else {
                        engine.ProcessImu(d);
                    }
                    ++n_imu;
                }
            }
        } else if (std::strncmp(line, "ODOM,", 5) == 0 || std::strncmp(line, "Odom,", 5) == 0 ||
                   std::strncmp(line, "ODOM ", 5) == 0 || std::strncmp(line, "Odom ", 5) == 0) {
            const bool is_csv = (line[4] == ',');
            double ovx, ovw;
            const char* fmt = is_csv ? "%lf,%lf,%lf" : "%lf %lf %lf";
            if (std::sscanf(line + 5, fmt, &t, &ovx, &ovw) == 3) {
                parsed_row = true;
                if (!has_t0) { t_first = t; has_t0 = true; }
                t_last = t;
                if (t >= t_first + skip_sec) {
                    if (has_wheel_slip && t >= slip_t0 && t <= slip_t1) {
                        ovx += slip_vx_add;
                        ovw += slip_vw_add;
                    }
                    if (has_wheel_lock && t >= lock_t0 && t <= lock_t1) {
                        ovx = 0.0;
                        ovw = 0.0;
                    }
                    const pose_fusion::OdomData d(t, ovx * odom_scale_inject, ovw);
                    if (bench_mode) {
                        const auto t0 = std::chrono::steady_clock::now();
                        engine.ProcessOdom(d);
                        algo_ns += std::chrono::duration<double, std::nano>(
                                       std::chrono::steady_clock::now() - t0).count();
                    } else {
                        engine.ProcessOdom(d);
                    }
                    ++n_odom;
                }
            }
        } else if (std::strncmp(line, "GNSS,", 5) == 0 || std::strncmp(line, "GNSS ", 5) == 0) {
            const bool is_csv = (line[4] == ',');
            int st = 0;
            double lat, lon, alt;
            const char* fmt = is_csv ? "%lf,%d,%lf,%lf,%lf" : "%lf %d %lf %lf %lf";
            if (std::sscanf(line + 5, fmt, &t, &st, &lat, &lon, &alt) == 5) {
                parsed_row = true;
                if (!has_t0) { t_first = t; has_t0 = true; }
                t_last = t;
                if (t >= t_first + skip_sec && !(has_blackout && t >= blackout_t0 && t <= blackout_t1)) {
                    // 解析 CSV 可选原生多普勒地速（v5=ve, v6=vn, m/s ENU）
                    bool has_vel = false;
                    pose_fusion::Vec3 vel_enu;
                    if (is_csv && use_csv_gnss_vel) {
                        const char* p = line + 5;
                        int commas_seen = 0;
                        while (*p != '\0' && *p != '\r' && *p != '\n' && commas_seen < 5) {
                            if (*p == ',') ++commas_seen;
                            ++p;
                        }
                        if (commas_seen == 5) {
                            const char* next = nullptr;
                            double ve = 0.0, vn = 0.0;
                            if (ParseCsvOptionalDouble(p, &next, ve) &&
                                ParseCsvOptionalDouble(next, &next, vn)) {
                                has_vel = true;
                                vel_enu = pose_fusion::Vec3(ve, vn, 0.0);
                            }
                        }
                    }
                    // 仅在 CSV 未提供原生多普勒速度时，按 --sim-gnss-vel 由干净位置差分模拟
                    if (!has_vel && sim_gnss_vel && (st == 4 || st == 5)) {
                        if (has_clean_gnss_prev) {
                            const double dt_g = t - clean_gnss_prev_t;
                            if (dt_g > 0.05 && dt_g < 5.0) {
                                const double lat_rad = lat * pose_fusion::kDeg2Rad;
                                const double vn = (lat - clean_gnss_prev_lat) * 111194.9266 / dt_g;
                                const double ve = (lon - clean_gnss_prev_lon) * 111194.9266 *
                                                  std::max(0.1, std::cos(lat_rad)) / dt_g;
                                if (std::hypot(ve, vn) < 40.0) {
                                    has_vel = true;
                                    vel_enu = pose_fusion::Vec3(ve, vn, 0.0);
                                }
                            }
                        }
                        clean_gnss_prev_t = t;
                        clean_gnss_prev_lat = lat;
                        clean_gnss_prev_lon = lon;
                        has_clean_gnss_prev = true;
                    }
                    if (has_gnss_spike && !spike_fired && t >= spike_t) {
                        lat += spike_dlat_deg;
                        spike_fired = true;
                    }
                    if (has_gnss_drift && t >= drift_t0 && t <= drift_t1) {
                        const double elapsed = t - drift_t0;
                        const double lat_rad = lat * pose_fusion::kDeg2Rad;
                        lat += (drift_vn * elapsed) / 111194.9266;
                        lon += (drift_ve * elapsed) / (111194.9266 * std::max(0.1, std::cos(lat_rad)));
                    }
                    if (has_gnss_multipath && t >= mp_t0 && t <= mp_t1) {
                        const double phase = t - mp_t0;
                        const double lat_rad = lat * pose_fusion::kDeg2Rad;
                        lat += (mp_amp * std::cos(2.0 * pose_fusion::kPi * phase / 5.5)) / 111194.9266;
                        lon += (mp_amp * std::sin(2.0 * pose_fusion::kPi * phase / 4.0)) /
                               (111194.9266 * std::max(0.1, std::cos(lat_rad)));
                    }
                    if (has_inj_delay && inj_delay_sec > 0.0) {
                        DelayedGnssRec drec;
                        drec.t = t;
                        drec.st = st;
                        drec.lat = lat;
                        drec.lon = lon;
                        drec.alt = alt;
                        drec.has_vel = has_vel;
                        drec.vel_enu = vel_enu;
                        gnss_delay_q.push_back(drec);
                        const double target_t = t - inj_delay_sec;
                        while (gnss_delay_q.size() > 1 && gnss_delay_q[1].t <= target_t) {
                            gnss_delay_q.pop_front();
                        }
                        if (gnss_delay_q.size() >= 2 && gnss_delay_q[0].t <= target_t &&
                            gnss_delay_q[1].t > target_t &&
                            gnss_delay_q[0].st == gnss_delay_q[1].st) {
                            const double a = (target_t - gnss_delay_q[0].t) /
                                             (gnss_delay_q[1].t - gnss_delay_q[0].t);
                            st = gnss_delay_q[0].st;
                            lat = gnss_delay_q[0].lat + a * (gnss_delay_q[1].lat - gnss_delay_q[0].lat);
                            lon = gnss_delay_q[0].lon + a * (gnss_delay_q[1].lon - gnss_delay_q[0].lon);
                            alt = gnss_delay_q[0].alt + a * (gnss_delay_q[1].alt - gnss_delay_q[0].alt);
                            if (gnss_delay_q[0].has_vel && gnss_delay_q[1].has_vel) {
                                has_vel = true;
                                vel_enu = gnss_delay_q[0].vel_enu +
                                          (gnss_delay_q[1].vel_enu - gnss_delay_q[0].vel_enu) * a;
                            } else {
                                has_vel = gnss_delay_q.front().has_vel;
                                vel_enu = gnss_delay_q.front().vel_enu;
                            }
                        } else if (gnss_delay_q.front().t <= target_t) {
                            st = gnss_delay_q.front().st;
                            lat = gnss_delay_q.front().lat;
                            lon = gnss_delay_q.front().lon;
                            alt = gnss_delay_q.front().alt;
                            has_vel = gnss_delay_q.front().has_vel;
                            vel_enu = gnss_delay_q.front().vel_enu;
                        }
                    }
                    pose_fusion::GnssData d(t, st, lat, lon, alt);
                    d.has_vel = has_vel;
                    d.vel_enu = vel_enu;
                    if (bench_mode) {
                        const auto t0 = std::chrono::steady_clock::now();
                        engine.ProcessGnss(d);
                        algo_ns += std::chrono::duration<double, std::nano>(
                                       std::chrono::steady_clock::now() - t0).count();
                    } else {
                        engine.ProcessGnss(d);
                    }
                    ++n_gnss;
                }
            }
        } else if (std::strncmp(line, "MAG,", 4) == 0 || std::strncmp(line, "MAG ", 4) == 0) {
            const bool is_csv = (line[3] == ',');
            double mx, my, mz;
            const char* fmt = is_csv ? "%lf,%lf,%lf,%lf" : "%lf %lf %lf %lf";
            if (std::sscanf(line + 4, fmt, &t, &mx, &my, &mz) == 4) {
                parsed_row = true;
                if (!has_t0) { t_first = t; has_t0 = true; }
                t_last = t;
                if (t >= t_first + skip_sec) {
                    if (has_mag_disturb && t >= mag_dist_t0 && t <= mag_dist_t1) {
                        const double ang = mag_dist_deg * pose_fusion::kDeg2Rad;
                        const double c = std::cos(ang), s = std::sin(ang);
                        const double rmx = c * mx - s * my;
                        const double rmy = s * mx + c * my;
                        mx = rmx * 1.4;
                        my = rmy * 1.4;
                    }
                    const pose_fusion::MagData d(t, pose_fusion::Vec3(mx, my, mz));
                    if (bench_mode) {
                        const auto t0 = std::chrono::steady_clock::now();
                        engine.ProcessMag(d);
                        algo_ns += std::chrono::duration<double, std::nano>(
                                       std::chrono::steady_clock::now() - t0).count();
                    } else {
                        engine.ProcessMag(d);
                    }
                    ++n_mag;
                }
            }
        }

        if (fout && parsed_row) {
            const pose_fusion::PoseState& gs = engine.GlobalState();
            gs.GetPose(x, y, z);
            gs.GetRPY(roll, pitch, yaw);
            gs.GetVelocity(vx, vw);
            std::fprintf(fout, out_csv ? "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n"
                                       : "%.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f\n",
                         x, y, z, roll, pitch, yaw, vx, vw);
            if (flocal) {
                double lx, ly, lz, lr, lp, lyaw, lvx, lvw;
                const pose_fusion::PoseState& ls = engine.LocalState();
                ls.GetPose(lx, ly, lz);
                ls.GetRPY(lr, lp, lyaw);
                ls.GetVelocity(lvx, lvw);
                std::fprintf(flocal, local_csv ? "%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%.6f\n"
                                               : "%.6f %.6f %.6f %.6f %.6f %.6f %.6f %.6f\n",
                             lx, ly, lz, lr, lp, lyaw, lvx, lvw);
            }
            if (x > max_x) max_x = x;
            if (x < min_x) min_x = x;
            if (y > max_y) max_y = y;
            if (y < min_y) min_y = y;
        }
    }

    std::fclose(fin);
    if (fout) std::fclose(fout);
    if (flocal) std::fclose(flocal);

    const pose_fusion::PoseState& gs = engine.GlobalState();
    gs.GetPose(x, y, z);
    gs.GetRPY(roll, pitch, yaw);
    gs.GetVelocity(vx, vw);
    const pose_fusion::HealthStatus h = engine.Health();

    if (bench_mode) {
        const long total_frames = n_imu + n_odom + n_gnss + n_mag;
        const double algo_ms = algo_ns * 1e-6;
        const double us_per_frame = (total_frames > 0) ? (algo_ns * 1e-3 / total_frames) : 0.0;
        const double khz = (algo_ms > 0.0) ? (total_frames / algo_ms) : 0.0;
        const double dur_s = std::max(0.0, t_last - t_first - skip_sec);
        const double rt_factor = (algo_ms > 0.0) ? (dur_s * 1000.0 / algo_ms) : 0.0;
        std::printf("bench %s | frames=%ld (imu=%ld odom=%ld gnss=%ld mag=%ld) | "
                    "cpu=%.2fms | %.2fus/frame | %.1fkHz | %.0fx real-time (dur=%.1fs)\n",
                    in_path.c_str(), total_frames, n_imu, n_odom, n_gnss, n_mag,
                    algo_ms, us_per_frame, khz, rt_factor, dur_s);
    } else {
        std::printf("x:% .3f y:% .3f z:% .3f yaw:% .3f vx:% .3f vw:% .3f\n", x, y, z, yaw, vx, vw);
        std::printf("max_x:% .3f min_x:% .3f max_y:% .3f min_y:% .3f\n", max_x, min_x, max_y, min_y);
    }
    std::printf("diag mode=%d yaw_lock=%d dt=%.4fs odom_scale=%.3f gnss_std=%.3fm odom_std=%.3fm/s "
                "mag_std=%.3frad max_spd=%.2fm/s rtk_hdg=%d mag_dist=%d "
                "lever=(%.3f,%.3f)[%d] imu_q=(%.3f,%.3f) slip=%d cusum=%.3f "
                "td=%.3fs odo_l=(%.3f,%.3f) m_yaw=%.2fd gsf=%d rb=%d\n",
                static_cast<int>(h.mode), h.yaw_locked ? 1 : 0, h.est_imu_dt, h.odom_scale,
                h.est_gnss_xy_std, h.est_odom_vx_std, h.est_mag_std, h.observed_max_speed,
                h.rtk_heading_count, h.mag_disturbed ? 1 : 0,
                h.est_lever_arm.x, h.est_lever_arm.y, h.lever_arm_updates,
                h.est_gyro_var, h.est_acce_var, h.wheel_slipping ? 1 : 0, h.rtk_cusum_norm,
                h.est_gnss_delay, h.est_odom_lever_arm.x, h.est_odom_lever_arm.y,
                h.est_imu_mount_yaw * pose_fusion::kRad2Deg,
                h.gsf_yaw_valid ? 1 : 0, h.rtk_rollbacks);
    return 0;
}
