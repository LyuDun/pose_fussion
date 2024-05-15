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

    std::ifstream fin("../../data/5.1.txt");
    std::ofstream fout("../../data/5.1out.txt");

    if (!fin) {
        std::cout << "未能找到文件" << std::endl;
        return -1;
    }


    int gnss_type;
    double time, gx, gy, gz, ax, ay, az, mx, my, mz, wl, wr, lat, lon, alt = 0.0;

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
                PoseFussion_IMUProcess(pose_fussion_ptr, (float)time, (float)DEG2RAD(gx), (float)DEG2RAD(gy), (float)DEG2RAD(gz), (float)ax, (float)ay, (float)az);
                auto afterTime = std::chrono::steady_clock::now();
                float duration_millsecond = std::chrono::duration<float, std::milli>(afterTime - beforeTime).count();
	            // std::cout  << "IMUProcess 毫秒:" << duration_millsecond << std::endl;
            } else if (data_type == "ODOM") {
                ss >> time >> wl >> wr;
                PoseFussion_OdomProcess(pose_fussion_ptr, (float)time, (float)wl, (float)wr);
            } else if (data_type == "GNSS") {
                auto beforeTime = std::chrono::steady_clock::now();
                ss >> time >> gnss_type >> lat >> lon >> alt;
                PoseFussion_GNSSProcess(pose_fussion_ptr, (float)time, (float)gnss_type, lat, lon, alt);
                auto afterTime = std::chrono::steady_clock::now();
                float duration_millsecond = std::chrono::duration<float, std::milli>(afterTime - beforeTime).count();
	            // std::cout << "GNSSProcess 毫秒:" << duration_millsecond  << " " << gnss_type << " " << lat << " "  << lon << " "  << alt << " "  << std::endl;
            } else if (data_type == "MAG") {
                auto beforeTime = std::chrono::steady_clock::now();
                ss >> time >> mx >> my >> mz;
                PoseFussion_MagProcess(pose_fussion_ptr, (float)time, (float)mx, (float)my, (float)mz);
                auto afterTime = std::chrono::steady_clock::now();
                float duration_millsecond = std::chrono::duration<float, std::milli>(afterTime - beforeTime).count();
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
                PoseFussion_TryInit(pose_fussion_ptr, (float)time, (float)gx, (float)gy, (float)gz, (float)ax, (float)ay, (float)az, (float)mx, (float)my, (float)mz);
            }
        }
        
        float x, y, z, roll, pitch, yaw = 0.0;
        PoseFussion_GetPoseRotation(pose_fussion_ptr, &x, &y, &z, &roll, &pitch, &yaw);
        fout << x << " " << y << " " << z << " " << roll << " " << pitch << " " << yaw << std::endl;

        // std::cout << roll << " " << pitch << " " << yaw << std::endl;
        // std::cout << x << " " << y << std::endl;
        // printf("x:%.3f y:%.3f yaw:%.3f\n", x, y, yaw);
    }

    if (fout.is_open()) fout.close();
    std::cout << "\r\n pose_fussion stop \r\n" << std::endl;

    return 0;
}