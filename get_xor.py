hex_str = "F0 79 E9 F6 42 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 00 79 E9 F6 42 00 00 00 00 00 00 00 00 00 00 00 00 79 E9 F6 42 04 00 00 00 00 00 00 00 00 00 00 00 00 79 E9 F6 42 00 00 00 00 00 00 00 00"

result = 0x00

for one_hex_str in hex_str.split(" "):
    # print(one_hex)
    hex_data = int(one_hex_str, 16)  # 将十六进制字符串转换为整数
    result ^= hex_data
print("hex_result:", hex(result))  # 输出异或结果