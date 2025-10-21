#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
实时SLAM建图系统
基于串口激光雷达数据的实时SLAM建图
"""

import serial
import struct
import numpy as np
import matplotlib.pyplot as plt
import matplotlib.animation as animation
from collections import deque
import threading
import time
import queue
import math
from scipy.spatial.distance import cdist
import cv2

from config import get_config

# 加载配置
serial_config = get_config('serial')
map_config = get_config('map')
slam_config = get_config('slam')
map_update_config = get_config('map_update')
viz_config = get_config('visualization')

# 串口参数
PORT = serial_config['port']
BAUD_RATE = serial_config['baud_rate']

# 地图参数
MAP_SIZE = map_config['size']
MAP_RESOLUTION = map_config['resolution']
GRID_SIZE = MAP_SIZE // MAP_RESOLUTION
MAP_CENTER = GRID_SIZE // 2

# SLAM参数
NUM_PARTICLES = slam_config['num_particles']
MOTION_NOISE = slam_config['motion_noise']
SENSOR_NOISE = slam_config['sensor_noise']
RESAMPLE_THRESHOLD = slam_config['resample_threshold']

class LidarDataParser:
    """激光雷达数据解析器"""
    
    def __init__(self):
        self.buffer = bytearray()
        
    def parse_packet(self, data):
        """解析数据包"""
        self.buffer.extend(data)
        packets = []
        
        while len(self.buffer) >= 13:  # 最小包长度
            # 查找数据头 0x5A 0xA5
            header_pos = -1
            for i in range(len(self.buffer) - 1):
                if self.buffer[i] == 0x5A and self.buffer[i+1] == 0xA5:
                    header_pos = i
                    break
            
            if header_pos == -1:
                # 没有找到数据头，清空缓冲区
                self.buffer.clear()
                break
            
            # 移除数据头前的无效数据
            if header_pos > 0:
                self.buffer = self.buffer[header_pos:]
            
            # 检查是否有足够的数据解析包头
            if len(self.buffer) < 13:
                break
                
            try:
                # 解析包头
                timestamp = struct.unpack('>H', self.buffer[2:4])[0]
                angle = struct.unpack('>H', self.buffer[4:6])[0] / 64.0
                distance = struct.unpack('>I', self.buffer[6:10])[0]
                is_busy = self.buffer[10]
                point_count = struct.unpack('>H', self.buffer[11:13])[0]
                
                # 计算完整包的长度
                packet_length = 13 + point_count * 5
                
                if len(self.buffer) < packet_length:
                    break  # 数据不完整，等待更多数据
                
                # 解析雷达数据点
                lidar_points = []
                for i in range(point_count):
                    offset = 13 + i * 5
                    if offset + 5 <= len(self.buffer):
                        signal_strength = self.buffer[offset]
                        point_angle = struct.unpack('>H', self.buffer[offset+1:offset+3])[0] / 64.0
                        point_distance = struct.unpack('>H', self.buffer[offset+3:offset+5])[0] / 4.0
                        
                        lidar_points.append({
                            'signal_strength': signal_strength,
                            'angle': point_angle,
                            'distance': point_distance
                        })
                
                packet = {
                    'timestamp': timestamp,
                    'robot_angle': angle,
                    'robot_distance': distance,
                    'is_busy': is_busy,
                    'point_count': point_count,
                    'lidar_points': lidar_points
                }
                
                packets.append(packet)
                
                # 移除已处理的数据
                self.buffer = self.buffer[packet_length:]
                
            except (struct.error, IndexError):
                # 解析错误，移除第一个字节继续查找
                self.buffer = self.buffer[1:]
                
        return packets

class Particle:
    """粒子类"""
    
    def __init__(self, x=0, y=0, theta=0, weight=1.0):
        self.x = x
        self.y = y
        self.theta = theta
        self.weight = weight

class ParticleFilterSLAM:
    """基于粒子滤波的SLAM算法"""
    
    def __init__(self, num_particles=NUM_PARTICLES):
        self.num_particles = num_particles
        self.particles = []
        self.map = np.ones((GRID_SIZE, GRID_SIZE)) * 0.5  # 占用栅格地图，0.5表示未知
        self.robot_path = []
        
        # 初始化粒子
        for _ in range(num_particles):
            particle = Particle(
                x=MAP_CENTER * MAP_RESOLUTION,  # 初始位置在地图中心
                y=MAP_CENTER * MAP_RESOLUTION,
                theta=0,
                weight=1.0 / num_particles
            )
            self.particles.append(particle)
    
    def predict(self, delta_distance, delta_angle):
        """预测步骤"""
        for particle in self.particles:
            # 添加运动噪声
            noisy_distance = delta_distance + np.random.normal(0, MOTION_NOISE)
            noisy_angle = delta_angle + np.random.normal(0, MOTION_NOISE * 0.1)
            
            # 更新粒子位置
            particle.x += noisy_distance * np.cos(particle.theta)
            particle.y += noisy_distance * np.sin(particle.theta)
            particle.theta += noisy_angle
            
            # 角度归一化
            particle.theta = self.normalize_angle(particle.theta)
    
    def update(self, lidar_points):
        """更新步骤"""
        total_weight = 0
        
        for particle in self.particles:
            # 计算粒子权重
            weight = self.calculate_particle_weight(particle, lidar_points)
            particle.weight = weight
            total_weight += weight
        
        # 归一化权重
        if total_weight > 0:
            for particle in self.particles:
                particle.weight /= total_weight
        
        # 计算有效粒子数
        effective_particles = 1.0 / sum([p.weight**2 for p in self.particles])
        
        # 重采样
        if effective_particles < self.num_particles * RESAMPLE_THRESHOLD:
            self.resample()
    
    def calculate_particle_weight(self, particle, lidar_points):
        """计算粒子权重"""
        if not lidar_points:
            return 1.0
        
        weight = 1.0
        
        for point in lidar_points:
            # 将激光点转换到全局坐标系
            angle_rad = np.radians(point['angle'])
            global_angle = particle.theta + angle_rad
            
            point_x = particle.x + point['distance'] * np.cos(global_angle)
            point_y = particle.y + point['distance'] * np.sin(global_angle)
            
            # 转换到栅格坐标
            grid_x = int(point_x / MAP_RESOLUTION)
            grid_y = int(point_y / MAP_RESOLUTION)
            
            # 检查边界
            if 0 <= grid_x < GRID_SIZE and 0 <= grid_y < GRID_SIZE:
                # 根据地图概率计算权重
                map_prob = self.map[grid_y, grid_x]
                if map_prob > 0.7:  # 已知障碍物
                    weight *= 0.9
                elif map_prob < 0.3:  # 已知自由空间
                    weight *= 0.1
                else:  # 未知区域
                    weight *= 0.5
        
        return weight
    
    def resample(self):
        """重采样"""
        weights = [p.weight for p in self.particles]
        indices = np.random.choice(
            range(self.num_particles), 
            size=self.num_particles, 
            p=weights
        )
        
        new_particles = []
        for i in indices:
            new_particle = Particle(
                x=self.particles[i].x,
                y=self.particles[i].y,
                theta=self.particles[i].theta,
                weight=1.0 / self.num_particles
            )
            new_particles.append(new_particle)
        
        self.particles = new_particles
    
    def get_best_estimate(self):
        """获取最佳位置估计"""
        # 使用加权平均
        total_weight = sum([p.weight for p in self.particles])
        if total_weight == 0:
            return self.particles[0].x, self.particles[0].y, self.particles[0].theta
        
        x = sum([p.x * p.weight for p in self.particles]) / total_weight
        y = sum([p.y * p.weight for p in self.particles]) / total_weight
        
        # 角度的加权平均需要特殊处理
        sin_sum = sum([np.sin(p.theta) * p.weight for p in self.particles]) / total_weight
        cos_sum = sum([np.cos(p.theta) * p.weight for p in self.particles]) / total_weight
        theta = np.arctan2(sin_sum, cos_sum)
        
        return x, y, theta
    
    def update_map(self, robot_x, robot_y, robot_theta, lidar_points):
        """更新占用栅格地图"""
        robot_grid_x = int(robot_x / MAP_RESOLUTION)
        robot_grid_y = int(robot_y / MAP_RESOLUTION)
        
        for point in lidar_points:
            if point['distance'] < 10:  # 忽略过近的点
                continue
                
            angle_rad = np.radians(point['angle'])
            global_angle = robot_theta + angle_rad
            
            # 激光终点
            end_x = robot_x + point['distance'] * np.cos(global_angle)
            end_y = robot_y + point['distance'] * np.sin(global_angle)
            
            end_grid_x = int(end_x / MAP_RESOLUTION)
            end_grid_y = int(end_y / MAP_RESOLUTION)
            
            # 使用Bresenham算法绘制射线
            self.bresenham_line(
                robot_grid_x, robot_grid_y,
                end_grid_x, end_grid_y,
                point['distance']
            )
    
    def bresenham_line(self, x0, y0, x1, y1, distance):
        """Bresenham直线算法更新地图"""
        dx = abs(x1 - x0)
        dy = abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        
        x, y = x0, y0
        
        while True:
            # 检查边界
            if 0 <= x < GRID_SIZE and 0 <= y < GRID_SIZE:
                if x == x1 and y == y1:
                    # 终点标记为障碍物
                    if distance > 50:  # 只有足够远的点才标记为障碍物
                        self.map[y, x] = min(1.0, self.map[y, x] + 0.1)
                else:
                    # 路径上的点标记为自由空间
                    self.map[y, x] = max(0.0, self.map[y, x] - 0.05)
            
            if x == x1 and y == y1:
                break
                
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x += sx
            if e2 < dx:
                err += dx
                y += sy
    
    @staticmethod
    def normalize_angle(angle):
        """角度归一化到[-π, π]"""
        while angle > np.pi:
            angle -= 2 * np.pi
        while angle < -np.pi:
            angle += 2 * np.pi
        return angle

class SLAMVisualizer:
    """SLAM可视化类"""
    
    def __init__(self, slam):
        self.slam = slam
        self.fig, (self.ax1, self.ax2) = plt.subplots(1, 2, figsize=(15, 7))
        
        # 地图显示
        self.ax1.set_title('占用栅格地图')
        self.ax1.set_xlim(0, GRID_SIZE)
        self.ax1.set_ylim(0, GRID_SIZE)
        self.ax1.set_aspect('equal')
        self.map_img = self.ax1.imshow(
            np.zeros((GRID_SIZE, GRID_SIZE)), 
            cmap='gray', 
            origin='lower',
            vmin=0, 
            vmax=1
        )
        
        # 粒子和轨迹显示
        self.ax2.set_title('粒子滤波和机器人轨迹')
        self.ax2.set_xlim(0, MAP_SIZE)
        self.ax2.set_ylim(0, MAP_SIZE)
        self.ax2.set_aspect('equal')
        
        self.particle_scatter = self.ax2.scatter([], [], c='blue', s=1, alpha=0.5)
        self.robot_scatter = self.ax2.scatter([], [], c='red', s=50, marker='o')
        self.path_line, = self.ax2.plot([], [], 'r-', linewidth=2)
        
        plt.tight_layout()
    
    def update(self):
        """更新可视化"""
        # 更新地图
        self.map_img.set_array(self.slam.map)
        
        # 更新粒子
        if self.slam.particles:
            particle_x = [p.x for p in self.slam.particles]
            particle_y = [p.y for p in self.slam.particles]
            self.particle_scatter.set_offsets(np.column_stack([particle_x, particle_y]))
        
        # 更新机器人位置和轨迹
        if self.slam.robot_path:
            path_x = [pos[0] for pos in self.slam.robot_path]
            path_y = [pos[1] for pos in self.slam.robot_path]
            
            self.path_line.set_data(path_x, path_y)
            
            # 当前位置
            current_x, current_y = path_x[-1], path_y[-1]
            self.robot_scatter.set_offsets([[current_x, current_y]])
        
        plt.draw()

class RealTimeSLAM:
    """实时SLAM系统主类"""
    
    def __init__(self, port=PORT, baud_rate=BAUD_RATE):
        self.port = port
        self.baud_rate = baud_rate
        self.parser = LidarDataParser()
        self.slam = ParticleFilterSLAM()
        self.visualizer = SLAMVisualizer(self.slam)
        
        self.data_queue = queue.Queue()
        self.running = False
        
        # 机器人状态
        self.last_robot_distance = 0
        self.last_robot_angle = 0
        self.first_data = True
        
    def serial_reader(self):
        """串口数据读取线程"""
        try:
            with serial.Serial(self.port, self.baud_rate, timeout=1) as ser:
                print(f"连接到串口 {self.port}，波特率 {self.baud_rate}")
                
                while self.running:
                    try:
                        data = ser.read(1024)  # 读取数据
                        if data:
                            packets = self.parser.parse_packet(data)
                            for packet in packets:
                                self.data_queue.put(packet)
                    except serial.SerialException as e:
                        print(f"串口错误: {e}")
                        break
                    except Exception as e:
                        print(f"数据解析错误: {e}")
                        
        except serial.SerialException as e:
            print(f"无法打开串口 {self.port}: {e}")
    
    def process_data(self, packet):
        """处理激光雷达数据包"""
        # 对激光雷达数据按角度排序
        lidar_points = sorted(packet['lidar_points'], key=lambda x: x['angle'])
        
        # 计算机器人运动
        if not self.first_data:
            delta_distance = packet['robot_distance'] - self.last_robot_distance
            delta_angle = np.radians(packet['robot_angle'] - self.last_robot_angle)
            
            # 角度差归一化
            while delta_angle > np.pi:
                delta_angle -= 2 * np.pi
            while delta_angle < -np.pi:
                delta_angle += 2 * np.pi
            
            # SLAM预测步骤
            self.slam.predict(delta_distance, delta_angle)
        else:
            self.first_data = False
        
        # SLAM更新步骤
        self.slam.update(lidar_points)
        
        # 获取最佳位置估计
        robot_x, robot_y, robot_theta = self.slam.get_best_estimate()
        
        # 更新地图
        self.slam.update_map(robot_x, robot_y, robot_theta, lidar_points)
        
        # 记录轨迹
        self.slam.robot_path.append((robot_x, robot_y))
        
        # 限制轨迹长度
        if len(self.slam.robot_path) > 1000:
            self.slam.robot_path = self.slam.robot_path[-1000:]
        
        # 更新状态
        self.last_robot_distance = packet['robot_distance']
        self.last_robot_angle = packet['robot_angle']
        
        print(f"时间戳: {packet['timestamp']}, "
              f"机器人位置: ({robot_x:.1f}, {robot_y:.1f}), "
              f"角度: {np.degrees(robot_theta):.1f}°, "
              f"激光点数: {len(lidar_points)}")
    
    def run(self):
        """运行SLAM系统"""
        self.running = True
        
        # 启动串口读取线程
        serial_thread = threading.Thread(target=self.serial_reader)
        serial_thread.daemon = True
        serial_thread.start()
        
        print("SLAM系统启动，按Ctrl+C停止...")
        
        try:
            plt.ion()  # 交互模式
            plt.show()
            
            while self.running:
                try:
                    # 处理数据队列
                    while not self.data_queue.empty():
                        packet = self.data_queue.get_nowait()
                        self.process_data(packet)
                    
                    # 更新可视化
                    self.visualizer.update()
                    plt.pause(0.01)  # 短暂暂停以更新显示
                    
                except queue.Empty:
                    time.sleep(0.01)
                except KeyboardInterrupt:
                    break
                    
        except KeyboardInterrupt:
            print("\n正在停止SLAM系统...")
        finally:
            self.running = False
            plt.ioff()

def main():
    """主函数"""
    print("实时SLAM建图系统")
    print("=" * 50)
    
    # 创建SLAM系统
    slam_system = RealTimeSLAM()
    
    try:
        # 运行系统
        slam_system.run()
    except Exception as e:
        print(f"系统错误: {e}")
    finally:
        print("系统已停止")

if __name__ == "__main__":
    main()