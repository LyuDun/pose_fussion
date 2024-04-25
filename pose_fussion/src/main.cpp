#include <iostream>
#include "pose_fussion.hpp"

int main(int argc, char** argv) {
    std::cout << "\r\n pose_fussion start \r\n" << std::endl;

    // pose_fusion::PoseFussion pose_fusion_act;

    // std::ifstream fin("../../data/4.txt");
    // std::ofstream fout("../../data/4out.txt");

    // if (!fin) {
    //     std::cout << "未能找到文件" << std::endl;
    //     return -1;
    // }


    // double time, gx, gy, gz, ax, ay, az, mx, my, mz, wl, wr, lat, lon, alt = 0.0;


    // while (!fin.eof()) {
    //     std::string line;
    //     std::getline(fin, line);
    //     if (line.empty()) {
    //         continue;
    //     }

    //     if (line[0] == '#') {
    //         // 以#开头的是注释
    //         continue;
    //     }

    //     // load data from line
    //     std::stringstream ss;
    //     ss << line;
    //     std::string data_type;
    //     ss >> data_type;

    //     if (pose_fusion_act.IsIMUInit()) {
    //         if (data_type == "IMU") {
    //             ss >> time >> gx >> gy >> gz >> ax >> ay >> az;
    //             pose_fusion_act.IMUProcess(pose_fusion::IMU(time, Vec3d(gx, gy, gz), Vec3d(ax, ay, az)));
    //         } else if (data_type == "ODOM") {
    //             ss >> time >> wl >> wr;
    //             pose_fusion_act.OdomProcess(pose_fusion::Odom(time, wl, wr));
    //         } else if (data_type == "GNSS") {
    //             ss >> time >> lat >> lon >> alt;
    //             pose_fusion_act.GNSSProcess(pose_fusion::GNSS(time, 4, Vec3d(lat, lon, alt)));
    //         } else if (data_type == "MAG") {
    //             ss >> time >> mx >> my >> mz;
    //             pose_fusion_act.MagProcess(pose_fusion::Mag(time, Vec3d(mx, my, mz)));
    //         }
    //     } else {
    //         if (data_type == "IMU") {
    //             ss >> time >> gx >> gy >> gz >> ax >> ay >> az;
    //         } else if (data_type == "MAG") {
    //             ss >> mx >> my >> mz;
    //         }
    //         pose_fusion_act.InitProcess(pose_fusion::IMU(time, Vec3d(gx, gy, gz), Vec3d(ax, ay, az)), pose_fusion::Mag(time, Vec3d(mx, my, mz)));
    //     }
        
    //     double x, y, z, roll, pitch, yaw = 0.0;
    //     pose_fusion_act.GetPose(x, y, z);
    //     pose_fusion_act.GetRotation(roll, pitch, yaw);
    //     fout << x << " " << y << " " << z << " " << roll << " " << pitch << " " << yaw << std::endl;

    //     // std::cout << roll << " " << pitch << " " << yaw << std::endl;
    //     // std::cout << x << " " << y << std::endl;
    //     printf("x:%.3f y:%.3f yaw:%.3f\n", x, y, yaw);
    // }

    // if (fout.is_open()) fout.close();
    std::cout << "\r\n pose_fussion stop \r\n" << std::endl;

    return 0;
}