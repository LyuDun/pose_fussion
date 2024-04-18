import os
import math
import numpy as np
import matplotlib.pyplot as plt

cwd = os.getcwd()
print(cwd)

data_in_path = os.path.join(cwd, "data/4.txt")
gnss_value = [[], []]

fussion_result_path = os.path.join(cwd, "data/4out.txt")
index = []
angle = []
fussion_result_value = [[], [], [], []]


def show_gnss():
    with open(data_in_path, 'r') as rfile:
        for row in rfile:
            split_data = row.split(" ")
            
            if (split_data[0] == "GNSS"):
                # print(split_data)
                gnss_value[0].append(float(split_data[2]))
                gnss_value[1].append(float(split_data[3]))

    # 绘制坐标数据
    plt.plot(gnss_value[0], gnss_value[1])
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
            if (num % 400 != 0):
                continue
            # if (num >= 20000):
            #     break
            x, y, z, angle1, angle2, angle3 = row.split(" ")
            angle3_float = float(angle3) + math.pi / 2
            print(x, y, angle3_float)
            fussion_result_value[0].append(float(x))
            fussion_result_value[1].append(float(y))
            # angle.append(angle3_float)
            # index.append(num)
            fussion_result_value[2].append(math.cos(angle3_float) * 0.1)
            fussion_result_value[3].append(math.sin(angle3_float) * 0.1)
            print(x, y,  math.sin(float(angle1)) * 0.1, math.cos(float(angle1)) * 0.1)

    # 绘制坐标数据
    plt.scatter(fussion_result_value[0], fussion_result_value[1], s=0.3)
    # plt.quiver(fussion_result_value[0], fussion_result_value[1], fussion_result_value[2] , fussion_result_value[3])
    # plt.plot(index, angle)
    plt.xlabel('X')
    plt.ylabel('Y')
    plt.title('fussion')
    plt.axis('equal')  # 设置X轴和Y轴比例相等
    plt.show()

show_gnss()
show_result()