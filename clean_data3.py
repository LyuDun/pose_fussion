import os
import math

cwd = os.getcwd()
print(cwd)

data_in_path = os.path.join(cwd, "data/3.txt")
gnss_value = []

result_path = os.path.join(cwd, "data/c3.txt")
result_value = []


def clean():
    with open(data_in_path, 'r') as rfile:
        for row in rfile:
            # row.replace('\n', '').replace('\r', '')
            # row.rstrip()
            row2 = row.replace("\n", "")
            split_data = row2.split(" ")
            
            if (split_data[0] == "GNSS"):
                timestamp = split_data[1]
                lat  = split_data[2]
                lon  = split_data[3]
                high = split_data[4]
                gnsstype = split_data[5]
                result_value.append("GNSS {} {} {} {} {}".format(float(timestamp), lat, lon, high, gnsstype) )
            elif (split_data[0] == "IMU"):
                # print(split_data)
                timestamp = split_data[1]
                gyrox = split_data[2]
                gyroy = split_data[3]
                gyroz = split_data[4]
                accx = split_data[5]
                accy = split_data[6]
                accz = split_data[7]

                result_value.append("IMU {} {} {} {} {} {} {}".format(float(timestamp), float(gyrox)*math.pi/180, float(gyroy)*math.pi/180, float(gyroz)*math.pi/180, accx, accy, accz))

    with open(result_path, 'w') as wfile:
        for data in result_value:
            wfile.write(data + '\n')

    for data in result_value:
        print(data)
clean()