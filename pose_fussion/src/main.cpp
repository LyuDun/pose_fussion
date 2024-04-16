#include <fstream>
#include <iostream>

#include "pose_fussion.hpp"

int main(int argc, char** argv) {
    std::cout << "\r\n pose_fussion start \r\n" << std::endl;

    pose_fusion::PoseFussion pose_fusion_act;

    std::ifstream fin("../../data/imu_mag3.txt");
    std::ofstream fout("../../data/imu_mag_out3.txt");

    if (!fin) {
        std::cout << "未能找到文件" << std::endl;
        return -1;
    }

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

        if (data_type == "IMU") {
            double time, gx, gy, gz, ax, ay, az, mx, my, mz = 0.0;
            // ss >> time >> gx >> gy >> gz >> ax >> ay >> az;
            ss >> time >> gx >> gy >> gz >> ax >> ay >> az >> mx >> my >> mz;
            bool is_init = pose_fusion_act.IsInit(pose_fusion::IMU(time, Vec3d(gx, gy, gz), Vec3d(ax, ay, az)), pose_fusion::Magnet(time, Vec3d(mx, my, mz)));
            if (is_init) {
                pose_fusion_act.IMUProcess(pose_fusion::IMU(time, Vec3d(gx, gy, gz), Vec3d(ax, ay, az)));
                pose_fusion_act.MagnetProcess(pose_fusion::IMU(time, Vec3d(gx, gy, gz), Vec3d(ax, ay, az)), pose_fusion::Magnet(time, Vec3d(mx, my, mz)));
            }
        } else if (data_type == "ODOM") {
            double time, wl, wr;
            ss >> time >> wl >> wr;
            pose_fusion_act.OdomProcess(pose_fusion::Odom(time, wl, wr));
        } else if (data_type == "GNSS") {
            double time, lat, lon, alt, heading;
            bool heading_valid;
            ss >> time >> lat >> lon >> alt >> heading >> heading_valid;
            pose_fusion_act.GNSSProcess(pose_fusion::GNSS(time, 4, Vec3d(lat, lon, alt)));
        }

        pose_fusion::NavStated fussion_state = pose_fusion_act.GetFussionState();
        double x, y, z, roll, pitch, yaw = 0.0;
        fussion_state.GetPose(x, y, z);
        fussion_state.GetRollPitchYaw(roll, pitch, yaw);
        fout << x << " " << y << " " << z << " " << roll << " " << pitch << " " << yaw << std::endl;

        // std::cout << roll << " " << pitch << " " << yaw << std::endl;
        // std::cout << x << " " << y << " " << z << std::endl;
    }

    if (fout.is_open()) fout.close();
    std::cout << "\r\n pose_fussion stop \r\n" << std::endl;

    return 0;
}