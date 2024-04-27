import struct

# 定义一个float32的时间戳
timestamp = 123.456

# 将时间戳转换为字节
timestamp_bytes = struct.pack('f', timestamp)

# 将字节转换为16进制表示
hex_representation = ''.join(format(byte, '02x') for byte in timestamp_bytes)

print("Float32时间戳的16进制表示:", hex_representation)