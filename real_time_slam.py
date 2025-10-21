#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
实时SLAM建图系统
基于串口激光雷达数据的实时建图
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
from scipy.spatial.distance import cdist
from scipy.optimize import minimize
import queue

class LidarData:
    """激光雷达数据结构"""
    def __init__(self, signal_strength, angle, distance):
        self.signal_strength = signal_strength
        self.angle = angle / 64.0  # 转换为真实角度
        self.distance = distance / 4.0  # 转换为真实距离(mm)
        self.x = self.distance * math.cos(math.radians(self.angle))
        self.y = self.distance * math.sin(math.radians(self.angle))

class RobotData:
    """小车数据结构"""
    def __init__(self, timestamp, heading_angle, total_distance, is_busy, lidar_count):
        self.timestamp = timestamp
        self.heading_angle = heading_angle / 64.0  # 转换为真实角度
        self.total_distance = total_distance
        self.is_busy = is_busy
        self.lidar_count = lidar_count
        self.lidar_data = []

class SLAMSystem:
    """实时SLAM系统"""
    
    def __init__(self, port='COM9', baud_rate=115200, map_size=1200):
        self.port = port
        self.baud_rate = baud_rate
        self.map_size = map_size  # cm
        
        # 地图相关
        self.map_resolution = 1.0  # cm per pixel
        self.map_width = int(map_size / self.map_resolution)
        self.map_height = int(map_size / self.map_resolution)
        self.occupancy_map = np.zeros((self.map_height, self.map_width), dtype=np.float32)
        
        # 机器人状态
        self.robot_x = self.map_width // 2
        self.robot_y = self.map_height // 2
        self.robot_theta = 0.0
        
        # 数据存储
        self.data_queue = queue.Queue()
        self.latest_scan = []
        self.scan_history = deque(maxlen=10)
        
        # 线程控制
        self.running = False
        self.serial_thread = None
        self.slam_thread = None
        
        # 可视化
        self.fig, self.ax = plt.subplots(figsize=(12, 12))
        self.ax.set_xlim(0, self.map_width)
        self.ax.set_ylim(0, self.map_height)
        self.ax.set_aspect('equal')
        self.ax.invert_yaxis()  # 图像坐标系
        
        # 绘图对象
        self.map_img = None
        self.robot_plot = None
        self.scan_plot = None
        
    def parse_data_packet(self, data):
        """解析数据包"""
        try:
            if len(data) < 11:  # 最小数据包长度
                return None
                
            # 检查数据头
            if data[0] != 0x5A or data[1] != 0xA5:
                return None
                
            # 解析数据头
            timestamp = struct.unpack('>H', data[2:4])[0]
            heading_angle = struct.unpack('>H', data[4:6])[0]
            total_distance = struct.unpack('>I', data[6:10])[0]
            is_busy = data[10]
            lidar_count = struct.unpack('>H', data[11:13])[0]
            
            # 创建机器人数据对象
            robot_data = RobotData(timestamp, heading_angle, total_distance, is_busy, lidar_count)
            
            # 解析激光雷达数据
            lidar_data_start = 13
            for i in range(lidar_count):
                if lidar_data_start + 5 * (i + 1) > len(data):
                    break
                    
                signal_strength = data[lidar_data_start + 5*i]
                angle = struct.unpack('>H', data[lidar_data_start + 5*i + 1:lidar_data_start + 5*i + 3])[0]
                distance = struct.unpack('>H', data[lidar_data_start + 5*i + 3:lidar_data_start + 5*i + 5])[0]
                
                lidar_point = LidarData(signal_strength, angle, distance)
                robot_data.lidar_data.append(lidar_point)
            
            return robot_data
            
        except Exception as e:
            print(f"数据解析错误: {e}")
            return None
    
    def sort_lidar_data(self, lidar_data):
        """按角度排序激光雷达数据"""
        return sorted(lidar_data, key=lambda x: x.angle)
    
    def filter_lidar_data(self, lidar_data, max_distance=5000, min_distance=50):
        """过滤激光雷达数据"""
        filtered_data = []
        for point in lidar_data:
            if min_distance <= point.distance <= max_distance and point.signal_strength > 0:
                filtered_data.append(point)
        return filtered_data
    
    def world_to_map(self, x, y):
        """世界坐标转换为地图坐标"""
        map_x = int((x + self.map_size/2) / self.map_resolution)
        map_y = int((y + self.map_size/2) / self.map_resolution)
        return map_x, map_y
    
    def map_to_world(self, map_x, map_y):
        """地图坐标转换为世界坐标"""
        x = (map_x * self.map_resolution) - self.map_size/2
        y = (map_y * self.map_resolution) - self.map_size/2
        return x, y
    
    def update_occupancy_map(self, scan_points):
        """更新占用栅格地图"""
        # 将激光雷达点转换为地图坐标
        for point in scan_points:
            # 转换到机器人坐标系
            robot_x = point.x
            robot_y = point.y
            
            # 转换到世界坐标系
            world_x = self.robot_x + robot_x * math.cos(self.robot_theta) - robot_y * math.sin(self.robot_theta)
            world_y = self.robot_y + robot_x * math.sin(self.robot_theta) + robot_y * math.cos(self.robot_theta)
            
            # 转换为地图坐标
            map_x, map_y = self.world_to_map(world_x, world_y)
            
            if 0 <= map_x < self.map_width and 0 <= map_y < self.map_height:
                # 更新占用概率
                self.occupancy_map[map_y, map_x] = min(1.0, self.occupancy_map[map_y, map_x] + 0.1)
        
        # 更新机器人位置周围的自由空间
        robot_map_x, robot_map_y = self.world_to_map(self.robot_x, self.robot_y)
        for point in scan_points:
            # 从机器人到激光点的路径标记为自由空间
            end_x, end_y = self.world_to_map(
                self.robot_x + point.x * math.cos(self.robot_theta) - point.y * math.sin(self.robot_theta),
                self.robot_y + point.x * math.sin(self.robot_theta) + point.y * math.cos(self.robot_theta)
            )
            
            # 使用Bresenham算法标记路径
            self.bresenham_line(robot_map_x, robot_map_y, end_x, end_y, free_space=True)
    
    def bresenham_line(self, x0, y0, x1, y1, free_space=False):
        """Bresenham直线算法"""
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        
        x, y = x0, y0
        while True:
            if 0 <= x < self.map_width and 0 <= y < self.map_height:
                if free_space:
                    self.occupancy_map[y, x] = max(0.0, self.occupancy_map[y, x] - 0.05)
                else:
                    self.occupancy_map[y, x] = min(1.0, self.occupancy_map[y, x] + 0.1)
            
            if x == x1 and y == y1:
                break
                
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x += sx
            if e2 < dx:
                err += dx
                y += sy
    
    def icp_algorithm(self, source_points, target_points, max_iterations=10):
        """简化的ICP算法"""
        if len(source_points) < 3 or len(target_points) < 3:
            return np.eye(3)
        
        # 转换为numpy数组
        source = np.array([[p.x, p.y] for p in source_points])
        target = np.array([[p.x, p.y] for p in target_points])
        
        # 初始变换矩阵
        transform = np.eye(3)
        
        for iteration in range(max_iterations):
            # 找到最近邻点
            distances = cdist(source, target)
            closest_indices = np.argmin(distances, axis=1)
            
            # 计算质心
            source_centroid = np.mean(source, axis=0)
            target_centroid = np.mean(target[closest_indices], axis=0)
            
            # 计算旋转和平移
            H = np.dot((source - source_centroid).T, (target[closest_indices] - target_centroid))
            U, S, Vt = np.linalg.svd(H)
            R = np.dot(Vt.T, U.T)
            
            if np.linalg.det(R) < 0:
                Vt[-1, :] *= -1
                R = np.dot(Vt.T, U.T)
            
            t = target_centroid - np.dot(R, source_centroid)
            
            # 更新变换矩阵
            new_transform = np.eye(3)
            new_transform[:2, :2] = R
            new_transform[:2, 2] = t
            transform = np.dot(new_transform, transform)
            
            # 更新源点
            source_homogeneous = np.column_stack([source, np.ones(len(source))])
            source = np.dot(source_homogeneous, transform.T)[:, :2]
            
            # 检查收敛
            if np.linalg.norm(t) < 0.1:
                break
        
        return transform
    
    def update_robot_pose(self, robot_data):
        """更新机器人位姿"""
        # 简单的里程计更新
        if hasattr(self, 'last_robot_data'):
            # 计算移动距离
            distance_diff = robot_data.total_distance - self.last_robot_data.total_distance
            if distance_diff > 0:
                # 更新机器人位置
                self.robot_x += distance_diff * math.cos(math.radians(robot_data.heading_angle))
                self.robot_y += distance_diff * math.sin(math.radians(robot_data.heading_angle))
                self.robot_theta = math.radians(robot_data.heading_angle)
        
        self.last_robot_data = robot_data
    
    def process_scan(self, robot_data):
        """处理单次扫描"""
        if not robot_data.lidar_data:
            return
        
        # 排序和过滤激光雷达数据
        sorted_data = self.sort_lidar_data(robot_data.lidar_data)
        filtered_data = self.filter_lidar_data(sorted_data)
        
        if len(filtered_data) < 10:  # 数据点太少
            return
        
        # 更新机器人位姿
        self.update_robot_pose(robot_data)
        
        # 如果有历史扫描，进行ICP匹配
        if len(self.scan_history) > 0:
            last_scan = self.scan_history[-1]
            transform = self.icp_algorithm(filtered_data, last_scan)
            
            # 应用变换更新机器人位姿
            dx = transform[0, 2]
            dy = transform[1, 2]
            self.robot_x += dx
            self.robot_y += dy
        
        # 更新占用栅格地图
        self.update_occupancy_map(filtered_data)
        
        # 保存当前扫描
        self.scan_history.append(filtered_data)
        self.latest_scan = filtered_data
    
    def serial_reader(self):
        """串口数据读取线程"""
        try:
            ser = serial.Serial(self.port, self.baud_rate, timeout=1)
            print(f"串口连接成功: {self.port}")
            
            buffer = b''
            while self.running:
                if ser.in_waiting > 0:
                    data = ser.read(ser.in_waiting)
                    buffer += data
                    
                    # 查找完整的数据包
                    while len(buffer) >= 13:  # 最小包长度
                        # 查找数据头
                        header_pos = buffer.find(b'\x5A\xA5')
                        if header_pos == -1:
                            buffer = b''
                            break
                        
                        if header_pos > 0:
                            buffer = buffer[header_pos:]
                        
                        if len(buffer) < 13:
                            break
                        
                        # 读取激光雷达点数
                        lidar_count = struct.unpack('>H', buffer[11:13])[0]
                        packet_length = 13 + lidar_count * 5
                        
                        if len(buffer) >= packet_length:
                            packet = buffer[:packet_length]
                            buffer = buffer[packet_length:]
                            
                            # 解析数据包
                            robot_data = self.parse_data_packet(packet)
                            if robot_data:
                                self.data_queue.put(robot_data)
                        else:
                            break
                
                time.sleep(0.001)  # 避免CPU占用过高
                
        except Exception as e:
            print(f"串口读取错误: {e}")
        finally:
            if 'ser' in locals():
                ser.close()
    
    def slam_processor(self):
        """SLAM处理线程"""
        while self.running:
            try:
                if not self.data_queue.empty():
                    robot_data = self.data_queue.get(timeout=0.1)
                    self.process_scan(robot_data)
                else:
                    time.sleep(0.01)
            except queue.Empty:
                continue
            except Exception as e:
                print(f"SLAM处理错误: {e}")
    
    def update_visualization(self, frame):
        """更新可视化"""
        # 清除之前的绘图
        self.ax.clear()
        
        # 绘制占用栅格地图
        if self.map_img is None:
            self.map_img = self.ax.imshow(self.occupancy_map, cmap='gray', origin='upper', 
                                        extent=[0, self.map_width, 0, self.map_height])
        else:
            self.map_img.set_array(self.occupancy_map)
        
        # 绘制机器人位置
        robot_map_x, robot_map_y = self.world_to_map(self.robot_x, self.robot_y)
        self.ax.plot(robot_map_x, robot_map_y, 'ro', markersize=8, label='Robot')
        
        # 绘制机器人朝向
        arrow_length = 20
        end_x = robot_map_x + arrow_length * math.cos(self.robot_theta)
        end_y = robot_map_y + arrow_length * math.sin(self.robot_theta)
        self.ax.arrow(robot_map_x, robot_map_y, end_x - robot_map_x, end_y - robot_map_y,
                     head_width=5, head_length=5, fc='red', ec='red')
        
        # 绘制最新扫描
        if self.latest_scan:
            scan_x = []
            scan_y = []
            for point in self.latest_scan:
                world_x = self.robot_x + point.x * math.cos(self.robot_theta) - point.y * math.sin(self.robot_theta)
                world_y = self.robot_y + point.x * math.sin(self.robot_theta) + point.y * math.cos(self.robot_theta)
                map_x, map_y = self.world_to_map(world_x, world_y)
                scan_x.append(map_x)
                scan_y.append(map_y)
            
            self.ax.scatter(scan_x, scan_y, c='blue', s=1, alpha=0.6, label='Lidar Scan')
        
        self.ax.set_xlim(0, self.map_width)
        self.ax.set_ylim(0, self.map_height)
        self.ax.set_aspect('equal')
        self.ax.set_title(f'Real-time SLAM - Robot: ({self.robot_x:.1f}, {self.robot_y:.1f})')
        self.ax.legend()
    
    def start(self):
        """启动SLAM系统"""
        self.running = True
        
        # 启动串口读取线程
        self.serial_thread = threading.Thread(target=self.serial_reader)
        self.serial_thread.daemon = True
        self.serial_thread.start()
        
        # 启动SLAM处理线程
        self.slam_thread = threading.Thread(target=self.slam_processor)
        self.slam_thread.daemon = True
        self.slam_thread.start()
        
        # 启动可视化
        ani = animation.FuncAnimation(self.fig, self.update_visualization, interval=100, blit=False)
        plt.show()
    
    def stop(self):
        """停止SLAM系统"""
        self.running = False
        if self.serial_thread:
            self.serial_thread.join()
        if self.slam_thread:
            self.slam_thread.join()

def main():
    """主函数"""
    # 创建SLAM系统
    slam = SLAMSystem(port='COM9', baud_rate=115200, map_size=1200)
    
    try:
        print("启动实时SLAM建图系统...")
        print("按Ctrl+C停止程序")
        slam.start()
    except KeyboardInterrupt:
        print("\n正在停止SLAM系统...")
        slam.stop()
        print("SLAM系统已停止")

if __name__ == "__main__":
    main()