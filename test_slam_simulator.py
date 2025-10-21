#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
SLAM系统模拟测试
用于测试SLAM算法，无需实际硬件
"""

import numpy as np
import matplotlib.pyplot as plt
import time
import threading
import queue
from slam_mapping import ParticleFilterSLAM, SLAMVisualizer, LidarDataParser
import struct

class SLAMSimulator:
    """SLAM模拟器"""
    
    def __init__(self):
        self.slam = ParticleFilterSLAM()
        self.visualizer = SLAMVisualizer(self.slam)
        self.data_queue = queue.Queue()
        self.running = False
        
        # 模拟机器人状态
        self.robot_x = 600  # 起始位置在地图中心 (cm)
        self.robot_y = 600
        self.robot_theta = 0
        self.robot_distance = 0
        self.timestamp = 0
        
        # 模拟环境 - 简单的房间
        self.walls = [
            # 外墙
            [(100, 100), (100, 1100)],  # 左墙
            [(100, 1100), (1100, 1100)],  # 上墙
            [(1100, 1100), (1100, 100)],  # 右墙
            [(1100, 100), (100, 100)],  # 下墙
            
            # 内部障碍物
            [(300, 300), (300, 500)],  # 竖直墙
            [(500, 700), (700, 700)],  # 水平墙
            [(800, 200), (800, 400)],  # 另一个竖直墙
        ]
    
    def simulate_lidar_scan(self):
        """模拟激光雷达扫描"""
        lidar_points = []
        
        # 生成360度扫描，每度一个点
        for angle_deg in range(0, 360, 2):  # 每2度一个点
            angle_rad = np.radians(angle_deg)
            
            # 发射激光
            max_range = 500  # 最大探测距离 50cm
            min_distance = max_range
            
            # 检查与所有墙的交点
            for wall in self.walls:
                distance = self.ray_wall_intersection(
                    self.robot_x, self.robot_y, 
                    self.robot_theta + angle_rad,
                    wall[0], wall[1]
                )
                
                if distance is not None and distance < min_distance:
                    min_distance = distance
            
            # 添加噪声
            if min_distance < max_range:
                noise = np.random.normal(0, 2)  # 2mm噪声
                min_distance = max(10, min_distance + noise)  # 最小距离10mm
                
                lidar_points.append({
                    'signal_strength': max(50, int(200 - min_distance / 2)),
                    'angle': angle_deg,
                    'distance': min_distance
                })
        
        return lidar_points
    
    def ray_wall_intersection(self, x0, y0, angle, wall_start, wall_end):
        """计算射线与墙的交点距离"""
        x1, y1 = wall_start
        x2, y2 = wall_end
        
        # 射线方向
        dx = np.cos(angle)
        dy = np.sin(angle)
        
        # 墙的方向向量
        wall_dx = x2 - x1
        wall_dy = y2 - y1
        
        # 计算交点
        denominator = dx * wall_dy - dy * wall_dx
        
        if abs(denominator) < 1e-10:  # 平行
            return None
        
        t = ((x1 - x0) * wall_dy - (y1 - y0) * wall_dx) / denominator
        u = ((x1 - x0) * dy - (y1 - y0) * dx) / denominator
        
        if t > 0 and 0 <= u <= 1:  # 有效交点
            distance = t
            return distance * 10  # 转换为mm
        
        return None
    
    def simulate_robot_movement(self):
        """模拟机器人运动"""
        # 简单的圆形运动
        dt = 0.1  # 时间步长
        linear_velocity = 50  # mm/s
        angular_velocity = 0.2  # rad/s
        
        # 更新位置
        self.robot_x += linear_velocity * dt * np.cos(self.robot_theta)
        self.robot_y += linear_velocity * dt * np.sin(self.robot_theta)
        self.robot_theta += angular_velocity * dt
        
        # 角度归一化
        while self.robot_theta > np.pi:
            self.robot_theta -= 2 * np.pi
        while self.robot_theta < -np.pi:
            self.robot_theta += 2 * np.pi
        
        self.robot_distance += linear_velocity * dt
        self.timestamp = (self.timestamp + 1) % 65536
    
    def generate_packet(self):
        """生成模拟数据包"""
        lidar_points = self.simulate_lidar_scan()
        
        packet = {
            'timestamp': self.timestamp,
            'robot_angle': np.degrees(self.robot_theta),
            'robot_distance': int(self.robot_distance),
            'is_busy': 0,
            'point_count': len(lidar_points),
            'lidar_points': lidar_points
        }
        
        return packet
    
    def data_generator(self):
        """数据生成线程"""
        while self.running:
            # 模拟机器人运动
            self.simulate_robot_movement()
            
            # 生成数据包
            packet = self.generate_packet()
            self.data_queue.put(packet)
            
            time.sleep(0.1)  # 10Hz更新频率
    
    def process_data(self, packet):
        """处理数据包（与实际系统相同的逻辑）"""
        # 对激光雷达数据按角度排序
        lidar_points = sorted(packet['lidar_points'], key=lambda x: x['angle'])
        
        # 计算机器人运动（使用真实值进行测试）
        if hasattr(self, 'last_robot_distance'):
            delta_distance = packet['robot_distance'] - self.last_robot_distance
            delta_angle = np.radians(packet['robot_angle'] - self.last_robot_angle)
            
            # 角度差归一化
            while delta_angle > np.pi:
                delta_angle -= 2 * np.pi
            while delta_angle < -np.pi:
                delta_angle += 2 * np.pi
            
            # SLAM预测步骤
            self.slam.predict(delta_distance, delta_angle)
        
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
        
        # 计算估计误差
        true_x, true_y = self.robot_x, self.robot_y
        error_x = abs(robot_x - true_x)
        error_y = abs(robot_y - true_y)
        
        print(f"时间戳: {packet['timestamp']}, "
              f"估计位置: ({robot_x:.1f}, {robot_y:.1f}), "
              f"真实位置: ({true_x:.1f}, {true_y:.1f}), "
              f"误差: ({error_x:.1f}, {error_y:.1f}), "
              f"激光点数: {len(lidar_points)}")
    
    def run(self):
        """运行模拟器"""
        self.running = True
        
        # 启动数据生成线程
        data_thread = threading.Thread(target=self.data_generator)
        data_thread.daemon = True
        data_thread.start()
        
        print("SLAM模拟器启动，按Ctrl+C停止...")
        print("模拟环境：简单房间with内部障碍物")
        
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
                    plt.pause(0.01)
                    
                except queue.Empty:
                    time.sleep(0.01)
                except KeyboardInterrupt:
                    break
                    
        except KeyboardInterrupt:
            print("\n正在停止模拟器...")
        finally:
            self.running = False
            plt.ioff()

def main():
    """主函数"""
    print("SLAM系统模拟测试")
    print("=" * 50)
    
    # 创建模拟器
    simulator = SLAMSimulator()
    
    try:
        # 运行模拟器
        simulator.run()
    except Exception as e:
        print(f"模拟器错误: {e}")
        import traceback
        traceback.print_exc()
    finally:
        print("模拟器已停止")

if __name__ == "__main__":
    main()