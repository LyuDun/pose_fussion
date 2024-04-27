#include <fcntl.h>
#include <stdbool.h>
#include <stdint.h>
#include <termios.h>
#include <unistd.h>

#include <iomanip>
#include <iostream>
#include <sstream>

#include "pose_fussion.hpp"

typedef unsigned char uint8_t;

uint8_t imu_type  = 0b10000000;
uint8_t mag_type  = 0b01000000;
uint8_t gnss_type = 0b00100000;
uint8_t odom_type = 0b00010000;

#pragma pack(1)
// 定义数据结构
struct SensorData {
    uint8_t update_type;
    float imu_timestamp;
    float gx;
    float gy;
    float gz;
    float ax;
    float ay;
    float az;
    float mag_timestamp;
    float mx;
    float my;
    float mz;
    float gnss_timestamp;
    uint8_t gnss_type;
    float lat;
    float lon;
    float alt;
    float odom_timestamp;
    float left_pulse;
    float right_pulse;
    uint8_t xor_data;
};
#pragma pack()

#pragma pack(1)
struct FussionData {
    float x;
    float y;
    float z;
    float roll;
    float pitch;
    float yaw;
    uint8_t xor_data;
};
#pragma pack()

char calculateXOR(char buffer[], int size) {
    char xor_result = 0;
    for (int i = 0; i < size; ++i) {
        xor_result ^= buffer[i];
    }
    return xor_result;
}

int main(int argc, char** argv) {
    std::cout << "\r\n pose_fussion start \r\n" << std::endl;
    pose_fusion::PoseFussion pose_fusion_act;

    int fd;
    struct termios tty;
    char standard_header[2] = {char(0xEB), char(0x90)};  // 0xEB90
    char query_header[2]    = {char(0xAA), char(0x55)};  // 0xAA55
    char header_buffer[2];
    char data_in_buffer[75];
    char data_fussion_buffer[25];
    ssize_t bytesRead;

    std::cout << "sizeof(standard_header):" << sizeof(standard_header) << std::endl;
    std::cout << "sizeof(query_header):" << sizeof(query_header) << std::endl;
    std::cout << "sizeof(data_in_buffer):" << sizeof(data_in_buffer) << std::endl;
    std::cout << "sizeof(data_fussion_buffer):" << sizeof(data_fussion_buffer) << std::endl;
    std::cout << "sizeof(SensorData):" << sizeof(SensorData) << std::endl;

    // 打开 /dev/ttyUSB0 串口端口
    const char* serial_port = "/dev/ttyUSB0";
    fd = open(serial_port, O_RDWR | O_NOCTTY);
    if (fd == -1) {
        std::cerr << "Error opening serial port." << serial_port << std::endl;
        return 1;
    }
    // 配置串口参数
    if (tcgetattr(fd, &tty) != 0) {
        std::cerr << "Error getting serial port attributes." << std::endl;
        close(fd);
        return 1;
    }
    // 配置波特率
    cfsetospeed(&tty, B115200);
    cfsetispeed(&tty, B115200);
    // 设置控制模式标志
    tty.c_cflag |= (CLOCAL | CREAD);
    // 设置控制模式标志
    tty.c_cflag &= ~PARENB;
    // 1位停止位
    tty.c_cflag &= ~CSTOPB;
    // 设置数据位为8位
    tty.c_cflag &= ~CSIZE;
    tty.c_cflag |= CS8;
    // 设置本地模式和接收使能
    tty.c_lflag &= ~(ICANON | ECHO | ECHOE | ISIG);
    // 禁用奇偶校验和去除输入的第8位
    tty.c_iflag &= ~(INPCK | ISTRIP);
    // 禁用输出处理
    tty.c_oflag &= ~OPOST;
    // 设置字符的最小读取数和超时时间
    tty.c_cc[VMIN]  = 1;
    tty.c_cc[VTIME] = 0;
    // 应用新的设置
    if (tcsetattr(fd, TCSANOW, &tty) != 0) {
        std::cerr << "Error setting serial port attributes." << std::endl;
        close(fd);
        return 1;
    }

    while (true) {
        bytesRead = read(fd, header_buffer, sizeof(header_buffer));
        if (bytesRead == -1) {
            std::cerr << "Error reading serial port." << std::endl;
            close(fd);
            return 1;
        }

        if (bytesRead > 0) {
            if (header_buffer[0] == standard_header[0] && header_buffer[1] == standard_header[1]) {
                std::cout <<"写入帧" << std::endl;
                // 写入帧
                // 循环读取数据直到达到指定长度
                int totalBytesRead = 0;
                while (totalBytesRead < sizeof(SensorData)) {
                    bytesRead = read(fd, data_in_buffer + totalBytesRead, sizeof(data_in_buffer) - totalBytesRead);
                    if (bytesRead == -1) {
                        std::cerr << "Error reading serial port." << std::endl;
                        close(fd);
                        return 1;
                    }
                    totalBytesRead += bytesRead;
                    // std::cout << "totalBytesRead:" << totalBytesRead << std::endl;
                }
                // std::cout << "totalBytesRead: " << totalBytesRead <<  "data_in_buffer size: " << sizeof(data_in_buffer) << std::endl;
                if (totalBytesRead == sizeof(SensorData)) {
                    SensorData sensor_data;
                    std::memcpy(&sensor_data, data_in_buffer, sizeof(SensorData));
                    if (sensor_data.update_type & imu_type) {
                        printf("update imu  time%.4f gx:%.4f gy:%.4f gz:%.4f ax:%.4f ay:%.4f az:%.4f \n", sensor_data.imu_timestamp, 
                        sensor_data.gx, sensor_data.gy, sensor_data.gz, sensor_data.ax, sensor_data.ay, sensor_data.az);
                    }
                    if (sensor_data.update_type & mag_type) {
                        printf("update mag  time:%.4f mx:%.4f my:%.4f mz:%.4f \n", sensor_data.mag_timestamp, sensor_data.mx, sensor_data.my, sensor_data.mz);
                    }
                    if (sensor_data.update_type & gnss_type) {
                        printf("update gnss time:%.4f type:%d lat:%.4f lon:%.4f alt:%.4f\n", sensor_data.gnss_timestamp, 
                            sensor_data.gnss_type, sensor_data.lat, sensor_data.lon, sensor_data.alt);
                    }
                    if (sensor_data.update_type & odom_type) {
                        printf("update odom time:%.4f lp:%.4f rp:%.4f\n", sensor_data.odom_timestamp, sensor_data.left_pulse, sensor_data.right_pulse);
                    }


                    // xor校验
                    int buffer_size      = sizeof(data_in_buffer) / sizeof(char);
                    int buffer_data_size = buffer_size - 1;
                    char cal_xor         = calculateXOR(data_in_buffer, buffer_data_size);
                    if (cal_xor == data_in_buffer[buffer_size - 1]) {
                        if (pose_fusion_act.IsIMUInit()) {
                            if (sensor_data.update_type & imu_type) {
                                pose_fusion_act.IMUProcess(pose_fusion::IMU(sensor_data.imu_timestamp, 
                                    Vec3d(sensor_data.gx, sensor_data.gy, sensor_data.gz), Vec3d(sensor_data.ax, sensor_data.ay, sensor_data.az)));
                            } else if (sensor_data.update_type & mag_type) {
                                pose_fusion_act.MagProcess(pose_fusion::Mag(sensor_data.mag_timestamp, Vec3d(sensor_data.mx, sensor_data.my, sensor_data.mz)));
                            } else if (sensor_data.update_type & gnss_type) {
                                pose_fusion_act.GNSSProcess(pose_fusion::GNSS(sensor_data.gnss_timestamp, 
                                    sensor_data.gnss_type, Vec3d(sensor_data.lat, sensor_data.lon, sensor_data.alt)));
                            } else if (sensor_data.update_type & odom_type) {
                                pose_fusion_act.OdomProcess(pose_fusion::Odom(sensor_data.odom_timestamp, sensor_data.left_pulse, sensor_data.right_pulse));
                            }
                        } else {
                            pose_fusion_act.InitProcess(pose_fusion::IMU(sensor_data.imu_timestamp, 
                            Vec3d(sensor_data.gx, sensor_data.gy, sensor_data.gz), Vec3d(sensor_data.ax, sensor_data.ay, sensor_data.az)), 
                            pose_fusion::Mag(sensor_data.mag_timestamp, Vec3d(sensor_data.mx, sensor_data.my, sensor_data.mz)));
                        }
                    } else {
                        std::cout << "xor 校验不正确" << std::endl;
                    }
                } else {
                    std::cout << "长度不匹配" << std::endl;
                }
            } else if (header_buffer[0] == query_header[0] && header_buffer[1] == query_header[1]) {
                std::cout <<"查询帧" << std::endl;
                // 查询帧
                // 向串口返回数据
                FussionData fussion_data;
                double x, y, z, roll, pitch, yaw = 0.0;
                printf("return x:%.4f y:%.4f z:%.4f roll:%.4f pitch:%.4f yaw:%.4f\n", x, y, z, roll, pitch, yaw);
                pose_fusion_act.GetPose(x, y, z);
                pose_fusion_act.GetRotation(roll, pitch, yaw);
                fussion_data.x     = x;
                fussion_data.y     = y;
                fussion_data.z     = z;
                fussion_data.roll  = roll;
                fussion_data.pitch = pitch;
                fussion_data.yaw   = yaw;

                std::memcpy(&data_fussion_buffer, &fussion_data, sizeof(FussionData));
                int buffer_size                      = sizeof(data_fussion_buffer) / sizeof(char);
                int buffer_data_size                 = buffer_size - 1;
                char cal_xor                         = calculateXOR(data_fussion_buffer, buffer_data_size);
                data_fussion_buffer[buffer_size - 1] = cal_xor;

                // std::cout << "standard_header size:" << sizeof(standard_header) << std::endl;
                // std::cout << "data_fussion_buffer size:" << sizeof(data_fussion_buffer) << std::endl;
                // 写帧头
                if (write(fd, standard_header, sizeof(standard_header)) < 0) {
                    std::cerr << "Error write serial port." << std::endl;
                    close(fd);
                    return 1;
                }
                // 写数据
                if (write(fd, data_fussion_buffer, sizeof(data_fussion_buffer)) < 0) {
                    std::cerr << "Error write serial port." << std::endl;
                    close(fd);
                    return 1;
                }
            }
        }

        usleep(5000); // 休眠 5 毫秒
    }

    std::cout << "\r\n pose_fussion stop \r\n" << std::endl;
    return 0;
}