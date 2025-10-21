#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
SLAM系统性能测试
测试不同配置下的性能表现
"""

import time
import numpy as np
import matplotlib
matplotlib.use('Agg')  # 非交互式后端

from slam_mapping import ParticleFilterSLAM, LidarDataParser
from test_slam_simulator import SLAMSimulator
from config import update_config
import psutil
import os

class PerformanceTester:
    """性能测试器"""
    
    def __init__(self):
        self.results = []
    
    def test_particle_filter_performance(self, num_particles_list):
        """测试不同粒子数量的性能"""
        print("测试粒子滤波性能...")
        
        for num_particles in num_particles_list:
            print(f"\n测试 {num_particles} 个粒子...")
            
            # 更新配置
            update_config('slam', {'num_particles': num_particles})
            
            # 创建SLAM系统
            slam = ParticleFilterSLAM(num_particles)
            
            # 生成测试数据
            test_data = self.generate_test_lidar_data()
            
            # 性能测试
            start_time = time.time()
            start_memory = psutil.Process(os.getpid()).memory_info().rss / 1024 / 1024
            
            # 运行100次更新
            for i in range(100):
                slam.predict(10, 0.1)  # 10mm移动，0.1弧度转向
                slam.update(test_data)
            
            end_time = time.time()
            end_memory = psutil.Process(os.getpid()).memory_info().rss / 1024 / 1024
            
            # 计算性能指标
            total_time = end_time - start_time
            avg_time_per_update = total_time / 100
            memory_usage = end_memory - start_memory
            
            result = {
                'num_particles': num_particles,
                'total_time': total_time,
                'avg_time_per_update': avg_time_per_update,
                'memory_usage': memory_usage,
                'updates_per_second': 100 / total_time
            }
            
            self.results.append(result)
            
            print(f"  总时间: {total_time:.2f}s")
            print(f"  平均更新时间: {avg_time_per_update*1000:.2f}ms")
            print(f"  内存使用: {memory_usage:.1f}MB")
            print(f"  更新频率: {result['updates_per_second']:.1f}Hz")
    
    def test_data_parser_performance(self):
        """测试数据解析性能"""
        print("\n测试数据解析性能...")
        
        parser = LidarDataParser()
        
        # 生成测试数据包
        test_packets = []
        for i in range(1000):
            packet_data = self.generate_test_packet_data(i)
            test_packets.append(packet_data)
        
        # 性能测试
        start_time = time.time()
        
        total_packets = 0
        for packet_data in test_packets:
            packets = parser.parse_packet(packet_data)
            total_packets += len(packets)
        
        end_time = time.time()
        
        total_time = end_time - start_time
        packets_per_second = total_packets / total_time
        
        print(f"  解析了 {total_packets} 个数据包")
        print(f"  总时间: {total_time:.2f}s")
        print(f"  解析速度: {packets_per_second:.1f} 包/秒")
    
    def test_map_update_performance(self):
        """测试地图更新性能"""
        print("\n测试地图更新性能...")
        
        slam = ParticleFilterSLAM()
        test_data = self.generate_test_lidar_data()
        
        start_time = time.time()
        
        # 运行100次地图更新
        for i in range(100):
            robot_x = 600 + i * 2
            robot_y = 600 + i * 2
            robot_theta = i * 0.1
            slam.update_map(robot_x, robot_y, robot_theta, test_data)
        
        end_time = time.time()
        
        total_time = end_time - start_time
        updates_per_second = 100 / total_time
        
        print(f"  总时间: {total_time:.2f}s")
        print(f"  地图更新频率: {updates_per_second:.1f}Hz")
    
    def generate_test_lidar_data(self):
        """生成测试激光雷达数据"""
        lidar_points = []
        
        for angle in range(0, 360, 2):
            lidar_points.append({
                'signal_strength': 150,
                'angle': angle,
                'distance': 200 + 50 * np.sin(np.radians(angle * 3))
            })
        
        return lidar_points
    
    def generate_test_packet_data(self, timestamp):
        """生成测试数据包"""
        import struct
        
        # 构造数据包
        packet = bytearray()
        
        # 数据头
        packet.extend([0x5A, 0xA5])
        
        # 时间戳
        packet.extend(struct.pack('>H', timestamp % 65536))
        
        # 机器人角度
        packet.extend(struct.pack('>H', int(45.0 * 64)))
        
        # 机器人距离
        packet.extend(struct.pack('>I', 1000 + timestamp * 10))
        
        # 忙碌状态
        packet.append(0x00)
        
        # 激光点数
        point_count = 180
        packet.extend(struct.pack('>H', point_count))
        
        # 激光点数据
        for i in range(point_count):
            packet.append(150)  # 信号强度
            angle = i * 2 * 64  # 角度
            packet.extend(struct.pack('>H', angle))
            distance = (200 + i) * 4  # 距离
            packet.extend(struct.pack('>H', distance))
        
        return bytes(packet)
    
    def print_summary(self):
        """打印性能测试总结"""
        print("\n" + "="*50)
        print("性能测试总结")
        print("="*50)
        
        if self.results:
            print("\n粒子滤波性能:")
            print("粒子数\t更新时间(ms)\t内存(MB)\t频率(Hz)")
            print("-" * 45)
            
            for result in self.results:
                print(f"{result['num_particles']}\t"
                      f"{result['avg_time_per_update']*1000:.1f}\t\t"
                      f"{result['memory_usage']:.1f}\t\t"
                      f"{result['updates_per_second']:.1f}")
        
        print("\n性能建议:")
        print("- 嵌入式设备: 50粒子, 4cm分辨率")
        print("- 普通PC: 100粒子, 2cm分辨率") 
        print("- 高性能设备: 200+粒子, 1cm分辨率")

def main():
    """主函数"""
    print("SLAM系统性能测试")
    print("="*50)
    
    tester = PerformanceTester()
    
    try:
        # 测试不同粒子数量
        particle_counts = [25, 50, 100, 150, 200]
        tester.test_particle_filter_performance(particle_counts)
        
        # 测试数据解析性能
        tester.test_data_parser_performance()
        
        # 测试地图更新性能
        tester.test_map_update_performance()
        
        # 打印总结
        tester.print_summary()
        
    except Exception as e:
        print(f"性能测试错误: {e}")
        import traceback
        traceback.print_exc()

if __name__ == "__main__":
    main()