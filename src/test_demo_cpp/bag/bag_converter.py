import struct
from pathlib import Path
from rosbags.highlevel import AnyReader
from rosbags.rosbag1 import Writer
from rosbags.typesys import Stores, get_types_from_msg, get_typestore

# 1. 建立两位“翻译官”
typestore_ros2 = get_typestore(Stores.ROS2_HUMBLE)
typestore_ros1 = get_typestore(Stores.ROS1_NOETIC)

# 2. 告诉工具 Livox 点的内部结构
livox_point_msg = """
uint32 offset_time
float32 x
float32 y
float32 z
uint8 reflectivity
uint8 tag
uint8 line
"""

# ROS 2 的消息定义
livox_custom_msg_ros2 = """
std_msgs/Header header
uint64 timebase
uint32 point_num
uint8  lidar_id
uint8[3]  rsvd
livox_ros_driver2/msg/CustomPoint[] points
"""

# ROS 1 的消息定义
livox_custom_msg_ros1 = """
std_msgs/Header header
uint64 timebase
uint32 point_num
uint8  lidar_id
uint8[3]  rsvd
livox_ros_driver/msg/CustomPoint[] points
"""

add_types_ros2 = {}
add_types_ros2.update(get_types_from_msg(livox_point_msg, 'livox_ros_driver2/msg/CustomPoint'))
add_types_ros2.update(get_types_from_msg(livox_custom_msg_ros2, 'livox_ros_driver2/msg/CustomMsg'))
typestore_ros2.register(add_types_ros2)

add_types_ros1 = {}
add_types_ros1.update(get_types_from_msg(livox_point_msg, 'livox_ros_driver/msg/CustomPoint'))
add_types_ros1.update(get_types_from_msg(livox_custom_msg_ros1, 'livox_ros_driver/msg/CustomMsg'))
typestore_ros1.register(add_types_ros1)

# 核心类型翻译逻辑：去除 /msg/，并翻译 Livox 话题
def to_ros1_type(ros2_type):
    if ros2_type == 'livox_ros_driver2/msg/CustomMsg':
        return 'livox_ros_driver/msg/CustomMsg'
    return ros2_type

# 3. 开始执行转换
input_bag = Path('calib_1min')
output_bag = 'calib_1min.bag'

print(f"正在读取 ROS 2 数据包: {input_bag} ...")

with AnyReader([input_bag], default_typestore=typestore_ros2) as reader, Writer(output_bag) as writer:
    conn_map = {}
    for conn in reader.connections:
        target_msgtype = to_ros1_type(conn.msgtype)
        conn_map[conn.id] = writer.add_connection(conn.topic, target_msgtype, typestore=typestore_ros1)
    
    count = 0
    for connection, timestamp, rawdata in reader.messages():
        # 让 ROS 2 翻译官解码原始二进制数据
        msg = typestore_ros2.deserialize_cdr(rawdata, connection.msgtype)
        
        # 重新编码为 ROS 1 的二进制格式（此时缺少 4 字节的 seq）
        ros1_raw = typestore_ros2.serialize_ros1(msg, connection.msgtype)
        
        # ★★★ 终极二进制手术：补全缺失的 4 字节 seq！★★★
        # 我们直接把 count 变量打包成 4 字节的无符号整数（'<I' 表示小端序 uint32）
        # 然后硬拼接到二进制数据的最开头！这就完美对齐了 ROS 1 的 Header 标准！
        ros1_raw = struct.pack('<I', count) + ros1_raw
        
        # 写入生成好的 ROS 1 bag 文件中
        writer.write(conn_map[connection.id], timestamp, ros1_raw)
        
        count += 1
        if count % 2000 == 0:
            print(f"已完美转换 {count} 帧数据...")

print(f"转换大功告成！已生成完美的 ROS 1 格式包: {output_bag}")