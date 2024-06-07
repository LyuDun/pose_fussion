#include <iostream>
#include <fstream>
// #include "pose_fussion.hpp"
#include <sstream>
#include <chrono>
#include "pose_fussion_wrapper.h"
#include "common/math_utils.h"
int main(int argc, char** argv) {
    std::cout << "\r\n pose_fussion start \r\n" << std::endl;

    void* pose_fussion_ptr = PoseFussion_Create();

    std::ifstream fin("../../data/6-4-1.txt");
    std::ofstream fout("../../data/6-4-1out.txt");

    if (!fin) {
        std::cout << "未能找到文件" << std::endl;
        return -1;
    }


    int gnss_type;
    double time, gx, gy, gz, ax, ay, az, mx, my, mz, odom_vx, odom_vw, lat, lon, alt = 0.0;
    double x, y, z, roll, pitch, yaw, vx, vw = 0.0;

    double max_x, max_y, min_x, min_y;
    max_x = max_y = -std::numeric_limits<double>::max();
    min_x = min_y = std::numeric_limits<double>::max();

    bool get_first_mag = false;
    bool get_first_imu = false;


    while (!fin.eof()) {
        std::string line;
        std::getline(fin, line);
        if (line.empty()) {
            continue;
        }

        if (line[0] == '#') {
            // 以#开头的是注释
            continue;
        }

        // load data from line
        std::stringstream ss;
        ss << line;
        std::string data_type;
        ss >> data_type;

        if (PoseFussion_IsInit(pose_fussion_ptr)) {
            if (data_type == "IMU") {
                ss >> time >> gx >> gy >> gz >> ax >> ay >> az;
                auto beforeTime = std::chrono::steady_clock::now();
                PoseFussion_IMUProcess(pose_fussion_ptr, time, gx, gy, gz, ax, ay, az);
                auto afterTime = std::chrono::steady_clock::now();
                double duration_millsecond = std::chrono::duration<double, std::milli>(afterTime - beforeTime).count();
	            // std::cout  << "IMUProcess 毫秒:" << duration_millsecond << std::endl;
            } else if (data_type == "ODOM" || data_type == "Odom") {
                ss >> time >> odom_vx >> odom_vw;
                if (odom_vx > 0.5) {
                    std::cout << "odom vx:" << odom_vx << " odom_vw:" << odom_vw << std::endl;
                }
                PoseFussion_OdomProcess(pose_fussion_ptr, time, odom_vx, odom_vw);
            } else if (data_type == "GNSS") {
                auto beforeTime = std::chrono::steady_clock::now();
                ss >> time >> gnss_type >> lat >> lon >> alt;
                PoseFussion_GNSSProcess(pose_fussion_ptr, time, gnss_type, lat, lon, alt);
                auto afterTime = std::chrono::steady_clock::now();
                double duration_millsecond = std::chrono::duration<double, std::milli>(afterTime - beforeTime).count();
	            // std::cout << "GNSSProcess 毫秒:" << duration_millsecond  << " " << gnss_type << " " << lat << " "  << lon << " "  << alt << " "  << std::endl;
            } else if (data_type == "MAG") {
                auto beforeTime = std::chrono::steady_clock::now();
                ss >> time >> mx >> my >> mz;
                PoseFussion_MagProcess(pose_fussion_ptr, time, mx, my, mz);
                auto afterTime = std::chrono::steady_clock::now();
                double duration_millsecond = std::chrono::duration<double, std::milli>(afterTime - beforeTime).count();
	            // std::cout << "MagProcess 毫秒:" << duration_millsecond << std::endl;
            }
        } else {
            if (data_type == "IMU") {
                ss >> time >> gx >> gy >> gz >> ax >> ay >> az;
                get_first_imu = true;
            } else if (data_type == "MAG") {
                ss >> time >> mx >> my >> mz;
                get_first_mag = true;
            }
            if (get_first_mag && get_first_imu) {
                // printf("init %f %f %f %f %f %f %f %f %f\n", gx, gy, gz, ax, ay, az, mx, my, mz);
                PoseFussion_TryInit(pose_fussion_ptr, time, gx, gy, gz, ax, ay, az, mx, my, mz);
            }
        }
        
        
        PoseFussion_GetPoseRotation(pose_fussion_ptr, &x, &y, &z, &roll, &pitch, &yaw);
        PoseFussion_GetVelocity(pose_fussion_ptr, &vx, &vw);
        fout << x << " " << y << " " << z << " " << roll << " " << pitch << " " << yaw << " " << vx << " " << vw << std::endl;

        // std::cout << roll << " " << pitch << " " << yaw << std::endl;
        // std::cout << x << " " << y << std::endl;
        // printf("x:% .3f y:% .3f yaw:% .3f vx:% .3f vw:% .3f\n", x, y, yaw, vx, vw);
        if (x > max_x) max_x = x;
        if (x < min_x) min_x = x;
        if (y > max_y) max_y = y;
        if (y < min_y) min_y = y;
    }

    if (fout.is_open()) fout.close();
    std::cout << "\r\n pose_fussion stop \r\n" << std::endl;
    printf("x:% .3f y:% .3f yaw:% .3f vx:% .3f vw:% .3f\n", x, y, yaw, vx, vw);
    printf("max_x:% .3f min_x:% .3f max_y:% .3f min_y:% .3f\n", max_x, min_x, max_y, min_y);
    return 0;
}