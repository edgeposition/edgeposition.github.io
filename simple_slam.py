#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
简化版实时SLAM建图系统
专门针对串口激光雷达数据优化
"""

import serial
import struct
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from collections import deque
import threading
import time
import math

class SimpleSLAM:
    """简化版SLAM建图器"""
    
    def __init__(self, map_size=1200, resolution=2.0):
        self.map_size = map_size  # cm
        self.resolution = resolution  # cm per pixel
        self.map_pixels = int(map_size / resolution)
        
        # 初始化地图 (0=未知, 0.5=空闲, 1=占用)
        self.occupancy_map = np.full((self.map_pixels, self.map_pixels), 0.5, dtype=np.float32)
        
        # 机器人状态
        self.robot_x = self.map_pixels // 2  # 像素坐标
        self.robot_y = self.map_pixels // 2
        self.robot_theta = 0.0  # 弧度
        
        # 历史轨迹
        self.trajectory = []
        
        # 地图更新参数
        self.max_range = 5000  # mm
        self.min_range = 50   # mm
        
    def update_robot_pose(self, heading_angle, total_distance):
        """更新机器人位姿"""
        self.robot_theta = math.radians(heading_angle)
        
        # 简单的轨迹更新（基于总距离）
        # 这里可以根据实际需要实现更复杂的里程计
        self.trajectory.append((self.robot_x, self.robot_y))
    
    def polar_to_cartesian(self, angle_deg, distance_mm):
        """极坐标转笛卡尔坐标"""
        angle_rad = math.radians(angle_deg)
        x = distance_mm * math.cos(angle_rad)
        y = distance_mm * math.sin(angle_rad)
        return x, y
    
    def world_to_map(self, x, y):
        """世界坐标转地图坐标"""
        map_x = int((x + self.map_size/2) / self.resolution)
        map_y = int((y + self.map_size/2) / self.resolution)
        return map_x, map_y
    
    def update_map(self, lidar_data):
        """更新占用栅格地图"""
        if not lidar_data:
            return
        
        # 按角度排序激光雷达数据
        sorted_lidar = sorted(lidar_data, key=lambda x: x['angle'])
        
        # 机器人位置（世界坐标，单位：cm）
        robot_world_x = (self.robot_x - self.map_pixels//2) * self.resolution
        robot_world_y = (self.robot_y - self.map_pixels//2) * self.resolution
        
        # 旋转矩阵
        cos_theta = math.cos(self.robot_theta)
        sin_theta = math.sin(self.robot_theta)
        
        for point in sorted_lidar:
            distance = point['distance']  # mm
            angle = point['angle']  # 度
            
            # 过滤无效数据
            if distance < self.min_range or distance > self.max_range:
                continue
            
            # 极坐标转笛卡尔坐标
            x, y = self.polar_to_cartesian(angle, distance)
            
            # 转换到世界坐标系
            world_x = robot_world_x + (x * cos_theta - y * sin_theta) / 10  # mm转cm
            world_y = robot_world_y + (x * sin_theta + y * cos_theta) / 10
            
            # 转换为地图坐标
            map_x, map_y = self.world_to_map(world_x, world_y)
            
            # 更新占用栅格
            if 0 <= map_x < self.map_pixels and 0 <= map_y < self.map_pixels:
                # 障碍物点
                self.occupancy_map[map_y, map_x] = 1.0
                
                # 更新从机器人到障碍物的射线（空闲区域）
                self.update_ray(robot_world_x, robot_world_y, world_x, world_y)
    
    def update_ray(self, start_x, start_y, end_x, end_y):
        """更新射线上的空闲区域"""
        # 将世界坐标转换为地图坐标
        start_map_x, start_map_y = self.world_to_map(start_x, start_y)
        end_map_x, end_map_y = self.world_to_map(end_x, end_y)
        
        # 使用Bresenham算法画线
        dx = abs(end_map_x - start_map_x)
        dy = abs(end_map_y - start_map_y)
        
        x_step = 1 if start_map_x < end_map_x else -1
        y_step = 1 if start_map_y < end_map_y else -1
        
        error = dx - dy
        x, y = start_map_x, start_map_y
        
        while True:
            if 0 <= x < self.map_pixels and 0 <= y < self.map_pixels:
                # 更新空闲概率（除了终点）
                if x != end_map_x or y != end_map_y:
                    self.occupancy_map[y, x] = 0.0
            
            if x == end_map_x and y == end_map_y:
                break
                
            e2 = 2 * error
            if e2 > -dy:
                error -= dy
                x += x_step
            if e2 < dx:
                error += dx
                y += y_step

class SerialSLAM:
    """串口SLAM主类"""
    
    def __init__(self, port='COM9', baud_rate=115200):
        self.port = port
        self.baud_rate = baud_rate
        self.serial_conn = None
        self.slam = SimpleSLAM()
        
        # 数据缓冲区
        self.buffer = bytearray()
        self.data_queue = deque(maxlen=50)
        
        # 线程控制
        self.running = False
        self.data_thread = None
        
        # 可视化
        plt.ion()  # 交互模式
        self.fig, self.ax = plt.subplots(figsize=(12, 12))
        self.ax.set_xlim(0, self.slam.map_pixels)
        self.ax.set_ylim(0, self.slam.map_pixels)
        self.ax.set_aspect('equal')
        self.ax.invert_yaxis()
        
        # 地图显示
        self.map_image = self.ax.imshow(
            self.slam.occupancy_map, 
            cmap='RdYlBu_r', 
            vmin=0, 
            vmax=1,
            origin='upper'
        )
        
        # 轨迹和机器人位置
        self.trajectory_line, = self.ax.plot([], [], 'r-', linewidth=2, label='轨迹')
        self.robot_marker, = self.ax.plot([], [], 'bo', markersize=10, label='机器人')
        
        self.ax.legend()
        self.ax.set_title('实时SLAM建图 - 激光雷达数据')
        self.ax.set_xlabel('X (像素)')
        self.ax.set_ylabel('Y (像素)')
        
        # 添加网格
        self.ax.grid(True, alpha=0.3)
    
    def connect_serial(self):
        """连接串口"""
        try:
            self.serial_conn = serial.Serial(
                port=self.port,
                baudrate=self.baud_rate,
                timeout=0.1
            )
            print(f"成功连接到串口 {self.port}")
            return True
        except Exception as e:
            print(f"串口连接失败: {e}")
            print("请检查串口号是否正确")
            return False
    
    def parse_packet(self, data):
        """解析数据包"""
        if len(data) < 13:  # 最小数据包长度
            return None
            
        try:
            # 检查数据头
            if data[0] != 0x5A or data[1] != 0xA5:
                return None
            
            # 解析时间戳
            timestamp = struct.unpack('>H', data[2:4])[0]
            
            # 解析车头朝向角度
            heading_angle = struct.unpack('>H', data[4:6])[0]
            
            # 解析总行驶距离
            total_distance = struct.unpack('>I', data[6:10])[0]
            
            # 解析是否忙
            is_busy = data[10]
            
            # 解析激光雷达点数
            lidar_count = struct.unpack('>H', data[11:13])[0]
            
            # 解析激光雷达数据
            lidar_data = []
            if len(data) >= 13 + lidar_count * 5:
                for i in range(lidar_count):
                    offset = 13 + i * 5
                    signal_strength = data[offset]
                    angle = struct.unpack('>H', data[offset+1:offset+3])[0]
                    distance = struct.unpack('>H', data[offset+3:offset+5])[0]
                    
                    # 转换为实际值
                    real_angle = angle / 64.0
                    real_distance = distance / 4.0
                    
                    lidar_data.append({
                        'signal': signal_strength,
                        'angle': real_angle,
                        'distance': real_distance
                    })
            
            return {
                'timestamp': timestamp,
                'heading_angle': heading_angle / 64.0,
                'total_distance': total_distance,
                'is_busy': is_busy,
                'lidar_count': lidar_count,
                'lidar_data': lidar_data
            }
            
        except Exception as e:
            print(f"数据包解析错误: {e}")
            return None
    
    def read_serial_data(self):
        """读取串口数据线程"""
        while self.running:
            try:
                if self.serial_conn and self.serial_conn.in_waiting > 0:
                    data = self.serial_conn.read(self.serial_conn.in_waiting)
                    self.buffer.extend(data)
                    
                    # 查找完整的数据包
                    while len(self.buffer) >= 13:
                        # 查找包头
                        header_pos = -1
                        for i in range(len(self.buffer) - 1):
                            if self.buffer[i] == 0x5A and self.buffer[i+1] == 0xA5:
                                header_pos = i
                                break
                        
                        if header_pos == -1:
                            # 没找到包头，清空缓冲区
                            self.buffer.clear()
                            break
                        
                        if header_pos > 0:
                            # 移除包头前的数据
                            self.buffer = self.buffer[header_pos:]
                        
                        if len(self.buffer) < 13:
                            break
                        
                        # 获取激光雷达点数
                        lidar_count = struct.unpack('>H', self.buffer[11:13])[0]
                        packet_length = 13 + lidar_count * 5
                        
                        if len(self.buffer) >= packet_length:
                            # 提取完整数据包
                            packet = self.buffer[:packet_length]
                            self.buffer = self.buffer[packet_length:]
                            
                            # 解析数据包
                            robot_data = self.parse_packet(packet)
                            if robot_data:
                                self.data_queue.append(robot_data)
                        else:
                            break
                else:
                    time.sleep(0.01)
                    
            except Exception as e:
                print(f"串口读取错误: {e}")
                time.sleep(0.1)
    
    def update_visualization(self):
        """更新可视化"""
        if not self.data_queue:
            return
        
        # 处理队列中的数据
        processed_count = 0
        while self.data_queue and processed_count < 5:  # 限制每次处理的数据包数量
            robot_data = self.data_queue.popleft()
            processed_count += 1
            
            # 更新SLAM
            self.slam.update_robot_pose(robot_data['heading_angle'], robot_data['total_distance'])
            self.slam.update_map(robot_data['lidar_data'])
        
        # 更新地图显示
        self.map_image.set_array(self.slam.occupancy_map)
        
        # 更新轨迹
        if len(self.slam.trajectory) > 1:
            traj_x = [pos[0] for pos in self.slam.trajectory]
            traj_y = [pos[1] for pos in self.slam.trajectory]
            self.trajectory_line.set_data(traj_x, traj_y)
        
        # 更新机器人位置
        self.robot_marker.set_data([self.slam.robot_x], [self.slam.robot_y])
        
        # 刷新显示
        self.fig.canvas.draw()
        self.fig.canvas.flush_events()
    
    def start(self):
        """启动SLAM系统"""
        if not self.connect_serial():
            return False
        
        self.running = True
        self.data_thread = threading.Thread(target=self.read_serial_data)
        self.data_thread.daemon = True
        self.data_thread.start()
        
        print("SLAM系统已启动")
        print("正在接收激光雷达数据...")
        print("按 Ctrl+C 停止")
        
        try:
            while self.running:
                self.update_visualization()
                time.sleep(0.1)  # 100ms更新一次
        except KeyboardInterrupt:
            self.stop()
        
        return True
    
    def stop(self):
        """停止SLAM系统"""
        self.running = False
        if self.serial_conn:
            self.serial_conn.close()
        print("SLAM系统已停止")

def main():
    """主函数"""
    # 串口参数
    PORT = 'COM9'  # 根据实际情况修改
    BAUD_RATE = 115200
    
    print("=== 实时SLAM建图系统 ===")
    print(f"串口: {PORT}")
    print(f"波特率: {BAUD_RATE}")
    print(f"地图尺寸: 1200x1200 cm")
    print(f"分辨率: 2 cm/pixel")
    print()
    
    # 创建SLAM系统
    slam_system = SerialSLAM(port=PORT, baud_rate=BAUD_RATE)
    
    # 启动系统
    slam_system.start()

if __name__ == "__main__":
    main()