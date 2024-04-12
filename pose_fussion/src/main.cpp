#include <fstream>
#include <iostream>

#include "pose_fussion.hpp"

int main(int argc, char** argv) {
    std::cout << "\r\n pose_fussion start \r\n" << std::endl;

    pose_fusion::PoseFussion pose_fusion_act;

    std::ifstream fin("../../data/1.txt");
    std::ofstream fout("../../data/out1.txt");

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
            double time, gx, gy, gz, ax, ay, az;
            ss >> time >> gx >> gy >> gz >> ax >> ay >> az;
            pose_fusion_act.IMUProcess(pose_fusion::IMU(time, Vec3d(gx, gy, gz), Vec3d(ax, ay, az)));
        } else if (data_type == "ODOM") {
            // double time, wl, wr;
            // ss >> time >> wl >> wr;
            // pose_fusion_act.OdomProcess(pose_fusion::Odom(time, wl, wr));
        } else if (data_type == "GNSS") {
            double time, lat, lon, alt, heading;
            bool heading_valid;
            ss >> time >> lat >> lon >> alt >> heading >> heading_valid;
            pose_fusion_act.GNSSProcess(pose_fusion::GNSS(time, 4, Vec3d(lat, lon, alt)));
            // pose_fusion_act.GNSSProcess(pose_fusion::GNSS(time, 4, Vec3d(lat, lon, alt), heading, heading_valid));
        }

        pose_fusion::NavStated fussion_state = pose_fusion_act.GetFussionState();
        fout << fussion_state.p_(0, 0) << " " << fussion_state.p_(1, 0) << " " << fussion_state.p_(2, 0) << std::endl;
        // std::cout << fussion_state.R_.unit_quaternion().coeffs().transpose() << std::endl;
        Vec3d euler_angles = fussion_state.GetSE3().unit_quaternion().toRotationMatrix().eulerAngles(0, 1, 2);
        double roll = euler_angles(2);
        double pitch = euler_angles(1);
        double yaw = euler_angles(0);
        std::cout << roll << " " << pitch << " " << yaw << std::endl;
        // std::cout << yaw << std::endl;
    }

    if (fout.is_open()) fout.close();
    std::cout << "\r\n pose_fussion stop \r\n" << std::endl;

    return 0;
}