import os
import math
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.ticker as ticke

cwd = os.getcwd()
print(cwd)

data_in_path = os.path.join(cwd, "data/6-25-2.txt")
gnss_value = [[], []]

mag_t = []
mag_x = []
mag_y = []
mag_z = []
mag_angle = []

imu_t = []
imu_gz = []

fussion_result_path = os.path.join(cwd, "data/6-25-2out.txt")
index = []
angle = []
fussion_result_value = [[], [], [], [], []]
num_l = []
vx_l = []
vw_l = []
odom_vx_l = []
odom_vw_l = []

def show_gnss():
    with open(data_in_path, 'r', encoding="utf-8") as rfile:
        for row in rfile:
            split_data = row.split(" ")
            try:
                if (split_data[0] == "GNSS"):
                    # print(split_data)
                    if split_data[2] != "4":
                        continue
                    gnss_value[0].append(float(split_data[3]))
                    gnss_value[1].append(float(split_data[4]))
                if (split_data[0] == "MAG"):
                    mag_t.append(float(split_data[1]))
                    mag_x.append(float(split_data[2]) / 2000)
                    mag_y.append(float(split_data[3]) / 2000)
                    mag_z.append(float(split_data[4]) / 2000)
                    mag_angle.append(math.atan2(float(split_data[3]), float(split_data[2])))
                if (split_data[0] == "IMU"):
                    imu_t.append(float(split_data[1]))
                    imu_gz.append(float(split_data[4]))
            except Exception as e:
                continue

    # 绘制坐标数据
    plt.scatter(gnss_value[0], gnss_value[1], s=0.1)
    plt.xlabel('X')
    plt.ylabel('Y')
    plt.title('gnss')
    plt.axis('equal')  # 设置X轴和Y轴比例相等
    plt.show()

def show_result():
    with open(fussion_result_path, 'r') as rfile:
        num = 0
        for row in rfile:
            num += 1
            # if (num % 300 != 0):
                # continue
                # pass
            # if (num >= 14000):
                # break
            num_l.append(num)
            x, y, z, angle1, angle2, angle3, vx, vw = row.split(" ")
            angle3_float = float(angle3)
            # print(x, y, angle3_float)
            # fussion_result_value[0].append(float(t))
            fussion_result_value[1].append(float(x))
            fussion_result_value[2].append(float(y))
            # fussion_result_value[3].append(angle3_float)
            vx_l.append(float(vx))
            vw_l.append(float(vw))
            # odom_vx_l.append(float(odom_vx))
            # odom_vw_l.append(float(odom_vw))
            # angle.append(angle3_float)
            # index.append(num)
            fussion_result_value[3].append(math.cos(angle3_float) * 0.1)
            fussion_result_value[4].append(math.sin(angle3_float) * 0.1)
            # print(x, y,  math.sin(float(angle1)) * 0.1, math.cos(float(angle1)) * 0.1)

    # 绘制坐标数据
    plt.scatter(fussion_result_value[1], fussion_result_value[2], s=0.2)
    # plt.text(fussion_result_value[1], fussion_result_value[2], fussion_result_value[3], fontsize=8, ha='right', va='bottom')
    # for x, y, theta in zip(fussion_result_value[1], fussion_result_value[2], fussion_result_value[3]):
        # plt.text(x, y, f'{theta:.2f}', fontsize=8, ha='right', va='bottom')

    # plt.quiver(fussion_result_value[1], fussion_result_value[2], fussion_result_value[3] , fussion_result_value[4])
    # plt.plot(index, angle)

show_gnss()
show_result()

# plt.figure()
# fig, ax = plt.subplots()
# plt.plot(mag_t, mag_x, color="black", linewidth=1, label='mx')#'bo-'表示蓝色实线，数据点实心原点标注
# plt.plot(mag_t, mag_y, color="green", linewidth=1, label='mx')#'bo-'表示蓝色实线，数据点实心原点标注
# plt.plot(mag_t, mag_z,  linewidth=1, label='mz')#'bo-'表示蓝色实线，数据点实心原点标注
# plt.plot(imu_t, imu_gz,  linewidth=1, label='gz')#'bo-'表示蓝色实线，数据点实心原点标注

# # plt.plot(fussion_result_value[0], fussion_result_value[1], color="red", linewidth=1, label='x')#'bo-'表示蓝色实线，数据点实心原点标注
# # plt.plot(fussion_result_value[0], fussion_result_value[2], color="blue", linewidth=1, label='y')#'bo-'表示蓝色实线，数据点实心原点标注
# plt.plot(mag_t, mag_angle, color="yellow", linewidth=1, label='angle')#'bo-'表示蓝色实线，数据点实心原点标注


# plt.plot(num_l, vx_l, color="black", linewidth=1, label='vx')#'bo-'表示蓝色实线，数据点实心原点标注
# plt.plot(num_l, odom_vx_l, color="green", linewidth=1, label='odom_vx')#'bo-'表示蓝色实线，数据点实心原点标注
# plt.plot(num_l, vw_l,  linewidth=1, label='vw')#'bo-'表示蓝色实线，数据点实心原点标注
# plt.plot(num_l, odom_vw_l,  linewidth=1, label='odom_vw')#'bo-'表示蓝色实线，数据点实心原点标注

# plt.legend()


plt.xlabel('t')
# plt.ylabel('Y')
plt.title('fussion')
plt.axis('equal')  # 设置X轴和Y轴比例相等
plt.show()

