import os
import numpy as np
import matplotlib.pyplot as plt

cwd = os.getcwd()
print(cwd)

data_in_path = os.path.join(cwd, "data/1.txt")
gnss_value = [[], []]

fussion_result_path = os.path.join(cwd, "data/out1.txt")
fussion_result_value = [[], []]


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
        for row in rfile:
            x, y, z = row.split(" ")
            fussion_result_value[0].append(float(x))
            fussion_result_value[1].append(float(y))

    # 绘制坐标数据
    plt.scatter(fussion_result_value[0], fussion_result_value[1], s=0.3)
    plt.xlabel('X')
    plt.ylabel('Y')
    plt.title('fussion')
    plt.axis('equal')  # 设置X轴和Y轴比例相等
    plt.show()

show_gnss()
show_result()