import struct
import time
from referee_msg.msg import Referee
from rm_interfaces.msg import Gimbal
from rclpy.node import Node
from tf2_ros import TransformBroadcaster
from math import pi
import threading
import glob
import rclpy
import serial


ENERGY_THRESHOLDS = [
    (0, 125),  # bit0: 剩余能量 > 125%
    (1, 100),  # bit1: 剩余能量 > 100%
    (2, 50),   # bit2: 剩余能量 > 50%
    (3, 30),   # bit3: 剩余能量 > 30%
    (4, 15),   # bit4: 剩余能量 > 15%
    (5, 5),    # bit5: 剩余能量 > 5%
    (6, 1),    # bit6: 剩余能量 > 1%
]

# 连接串口
ser=0
def find_usb_devices():

    global ser
    usb_devices = glob.glob('/dev/ttyACM*')
    print(usb_devices)
    for device in usb_devices:
        ser = serial.Serial(device, 921600)
        if ser.is_open:
            #print("Trying to connect to:", device)
            time.sleep(0.1)
            while ser.in_waiting>0:
                data = ser.read()
                if data:
                    print('device found:%s',ser)
                    return 1
            ser.close()
            continue
    print("No device found")
    return 0


class RNode(Node):
    def __init__(self):
        super().__init__("receive_c_node")
        self.declare_parameter('offset',0.005)
        self.br = TransformBroadcaster(self)
        self.publish_gimbal = self.create_publisher(Gimbal,"/serial/gimbal_status",10)
        self.publish_referee = self.create_publisher(Referee,"Referee",10)
        self.declare_parameter('use_fake_referee', False)
        self.declare_parameter('self_color', 'red')

        self.use_fake_referee = self.get_parameter('use_fake_referee').get_parameter_value().bool_value
        print(self.use_fake_referee)
        self.color = 1 if( self.get_parameter('self_color').get_parameter_value().string_value == 'red') else 0 #0 打红 1打蓝
        if self.use_fake_referee == True:
            self.get_logger().warning("Using fake referee, no referee data will be published")


    def receive_from_c(self):
        while 1:
            head = ser.read()
            #print(head.hex())
            if head.hex() == 'aa':
                rx_buffer = []
                #print('receive_message')
                rx_buffer.append(head.hex())
                length = ser.read()
                rx_buffer.append(length.hex())
                while len(rx_buffer) < int.from_bytes(length, byteorder='big'):  # 至少包含帧头、帧长度和CRC校验位的长度
                    rx_buffer.append(ser.read().hex())
                # print(rx_buffer)
                try:
                    # print(rx_buffer)
                    self.parse_message(rx_buffer)    # 发布消息
                except Exception as e:
                    print("Error:",str(e))


    def pack_ros_message(self, fields, message, ros2_msg):
        """
        通用解析函数，将 message 按 fields 解析并赋值到 ros2_msg 对象。
        fields 支持两种格式：
        普通字段：
            (start, end, fmt, attr, comment)
        需要二次解包的字段：
            (start, end, fmt, attr, comment, decoder)
        decoder:
            一个函数，输入 struct.unpack 后得到的原始值，输出最终写入 ROS2 msg 的值。
        """
        for field in fields:
            start, end, fmt, attr, comment = field[:5]
            decoder = None
            if len(field) >= 6:
                decoder = field[5]
            hex_str = ''.join(message[start:end])
            raw_value = struct.unpack(fmt, bytes.fromhex(hex_str))[0]
            if decoder is not None:
                value = decoder(raw_value)
            else:
                value = raw_value
            setattr(ros2_msg, attr, value)
        return ros2_msg
    def parse_message(self,message):
        # 检查帧头4
        if message[0] != 'aa':
            raise ValueError("Invalid header")
        # 解析帧长度
        length = message[1]
        if len(message) != int(length,16):
            raise ValueError("Invalid message length")
        # 检查CRC校验位
        # crc = crc8(message[3:-1])
        # if crc != message[-1]:
        #     raise ValueError("CRC check failed")
        # 解析命令字
        cmd_id = message[2]
        if cmd_id == '18':
            # (起始位，终止位的后一位,ROS2_MSG中名称，中文名称)    
            fields = [
                (3, 5, '<H', 'remain_hp', '剩余血量'),
                (5, 7, '<H', 'max_hp', '总血量'),
                (7, 9, '<H', 'bullet_remaining_num_17mm', '剩余子弹'),
                (9, 11, '<H', 'bullet_cooling_speed', '热量冷却速率'),
                (11, 13, '<H', 'shooter_heat_limit', '枪口热量上限'),
                (13, 15, '<H', 'shooter_heat_now', '当前枪口热量'),
                (15, 16, '<B', 'remain_energy', '剩余底盘能量百分比', self.decode_energy_percent),
                (16, 17, '<B', 'health_state', '健康状态'),
                (17, 18, '<B', 'state_now', '当前姿态'),
                (18, 20, '<H', 'stage_remain_time', '比赛阶段剩余时间'),
                (20, 21, '<B', 'game_progress', '比赛阶段'),
                (21, 23, '<H', 'ally_outpost_hp', '我方前哨站血量'),
                (23, 25, '<H', 'ally_base_hp', '我方基地血量'),
                (25, 27, '<H', 'enemy_outpost_hp', '敌方前哨站血量'),
                (27, 29, '<H', 'enemy_base_hp', '敌方基地血量'),
                (29, 33, '<I', 'rfid_status', 'rifd'),
                (33, 34, '<B', 'fortress_status', '守堡垒'),
                (34, 35, '<B', 'enemy_outpost_alive', '前哨活'),
                (35, 36, '<B', 'catch_hero', '抓英雄'),
                (36, 37, '<B', 'catch_engineer', '抓工程'),
                (37, 38, '<B', 'rush_home', '冲家'),
                (38, 39, '<B', 'bumpy_exist_enemy', '路段有人'),
                (39, 40, '<B', 'enemy_base_flower', '对方基地开花'),
                (40, 41, '<B', 'could_fire', '发射机构'),                         
                (41, 42, '<B', 'whether_buff_activate', 'buff是否可以被激活 uint8'),
                (42, 43, '<B', 'buff_status', 'buff状态 uint8'),
                (43, 44, '<B', 'dart_status', '飞镖命中状态 uint8'),
                (44, 45, '<B', 'enemy_hero_invincible', '敌方英雄无敌 bool'),
                (45, 46, '<B', 'enemy_engineer_invincible', '敌方工程无敌 bool'),
                (46, 47, '<B', 'enemy_infantry3_invincible', '敌方3号步兵无敌 bool'),
                (47, 48, '<B', 'enemy_infantry4_invincible', '敌方4号步兵无敌 bool'),
                (48, 49, '<B', 'enemy_sentry_invincible', '敌方哨兵无敌 bool'),
                ]    
            referee_data = Referee()
            referee_data = self.pack_ros_message(fields, message, referee_data)
            if referee_data != None and self.use_fake_referee == False:
                self.publish_referee.publish(referee_data)
                    


        if cmd_id == '14':
            fields = [
                (3, 7, '<f', 'pitch', '俯仰角 float32'),
                (7, 11, '<f', 'roll', '横滚角 float32'),
                (11, 15, '<f', 'yaw', '偏航角 float32'),
                (15, 19, '<f', 'big_yaw', '大偏航角 float32'),

                (19, 20, '<B', 'mode', '模式 uint8'),

                # 四元数
                (20, 24, '<f', 'w', '四元数 w float32'),
                (24, 28, '<f', 'x', '四元数 x float32'),
                (28, 32, '<f', 'y', '四元数 y float32'),
                (32, 36, '<f', 'z', '四元数 z float32'),

                # 角速度
                (36, 40, '<f', 'small_yaw_speed', '小偏航角速度 float32'),
                (40, 44, '<f', 'pitch_speed', '俯仰角速度 float32'),

                # 子弹信息
                (44, 48, '<f', 'bullet_speed', '子弹速度 float32'),
                (48, 49, '<B', 'bullet_shoot_num', '子弹发射数量 uint8'),

                

            # print(message)

            ]  
            
            gimbal_msg = Gimbal()
            gimbal_msg = self.pack_ros_message(fields, message, gimbal_msg)
            # print(gimbal_msg)
            if gimbal_msg != None:
                self.publish_gimbal.publish(gimbal_msg)
        
        
    def decode_energy_percent(self,raw_value: int) -> int:
        """
        将裁判系统反馈的底盘剩余能量 bit mask 解包为 int 百分比。
        """
        mask = int(raw_value) & 0x7F  # 只取 bit0 ~ bit6
        energy_percent = 0
        for bit, percent in ENERGY_THRESHOLDS:
            if mask & (1 << bit):
                energy_percent = max(energy_percent, percent)

        return int(energy_percent)

def main(args=None):
    rclpy.init(args=args)
    find_usb_devices()
    receive_c_node = RNode()
    thread = threading.Thread(target=receive_c_node.receive_from_c)
    thread.start()
    rclpy.spin(receive_c_node)
    receive_c_node.destroy_node()
    rclpy.shutdown()
