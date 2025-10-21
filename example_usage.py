#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
SLAM系统使用示例
演示如何使用不同的配置运行SLAM系统
"""

import sys
import os
sys.path.append(os.path.dirname(os.path.abspath(__file__)))

from slam_mapping import RealTimeSLAM
from test_slam_simulator import SLAMSimulator
from config import update_config, get_config
import matplotlib
matplotlib.use('TkAgg')  # 使用交互式后端

def example_real_hardware():
    """实际硬件示例"""
    print("=== 实际硬件SLAM示例 ===")
    
    # 更新串口配置
    update_config('serial', {
        'port': '/dev/ttyUSB0',  # Linux串口
        'baud_rate': 115200
    })
    
    # 更新SLAM参数以获得更好性能
    update_config('slam', {
        'num_particles': 150,
        'motion_noise': 0.05,
        'sensor_noise': 3.0
    })
    
    # 创建SLAM系统
    config = get_config('serial')
    slam_system = RealTimeSLAM(
        port=config['port'],
        baud_rate=config['baud_rate']
    )
    
    print(f"串口: {config['port']}")
    print(f"波特率: {config['baud_rate']}")
    print("按Ctrl+C停止系统...")
    
    try:
        slam_system.run()
    except KeyboardInterrupt:
        print("\n系统已停止")

def example_simulator():
    """模拟器示例"""
    print("=== SLAM模拟器示例 ===")
    
    # 更新模拟器配置
    update_config('simulator', {
        'linear_velocity': 30,  # 降低速度
        'angular_velocity': 0.15,
        'noise_level': 1.0
    })
    
    # 更新SLAM参数
    update_config('slam', {
        'num_particles': 100,
        'motion_noise': 0.1
    })
    
    # 创建模拟器
    simulator = SLAMSimulator()
    
    print("模拟环境：房间with障碍物")
    print("按Ctrl+C停止模拟器...")
    
    try:
        simulator.run()
    except KeyboardInterrupt:
        print("\n模拟器已停止")

def example_high_precision():
    """高精度配置示例"""
    print("=== 高精度SLAM配置示例 ===")
    
    # 高精度配置
    update_config('slam', {
        'num_particles': 300,  # 更多粒子
        'motion_noise': 0.02,  # 更低噪声
        'sensor_noise': 1.0,
        'resample_threshold': 0.3  # 更频繁重采样
    })
    
    update_config('map', {
        'resolution': 1  # 更高分辨率 1cm/pixel
    })
    
    simulator = SLAMSimulator()
    
    print("高精度配置：300粒子，1cm分辨率")
    print("注意：高精度配置需要更多计算资源")
    print("按Ctrl+C停止...")
    
    try:
        simulator.run()
    except KeyboardInterrupt:
        print("\n高精度模拟器已停止")

def example_fast_mode():
    """快速模式示例"""
    print("=== 快速模式SLAM示例 ===")
    
    # 快速模式配置
    update_config('slam', {
        'num_particles': 50,   # 较少粒子
        'resample_threshold': 0.7  # 较少重采样
    })
    
    update_config('map', {
        'resolution': 4  # 较低分辨率 4cm/pixel
    })
    
    update_config('visualization', {
        'update_rate': 5,  # 较低更新频率
        'path_length_limit': 500
    })
    
    simulator = SLAMSimulator()
    
    print("快速模式：50粒子，4cm分辨率")
    print("适合性能有限的设备")
    print("按Ctrl+C停止...")
    
    try:
        simulator.run()
    except KeyboardInterrupt:
        print("\n快速模式已停止")

def main():
    """主菜单"""
    print("SLAM系统使用示例")
    print("=" * 50)
    print("1. 实际硬件示例 (需要连接硬件)")
    print("2. 模拟器示例 (推荐)")
    print("3. 高精度配置示例")
    print("4. 快速模式示例")
    print("0. 退出")
    
    while True:
        try:
            choice = input("\n请选择示例 (0-4): ").strip()
            
            if choice == '0':
                print("退出程序")
                break
            elif choice == '1':
                example_real_hardware()
            elif choice == '2':
                example_simulator()
            elif choice == '3':
                example_high_precision()
            elif choice == '4':
                example_fast_mode()
            else:
                print("无效选择，请输入0-4")
                
        except KeyboardInterrupt:
            print("\n\n程序被中断")
            break
        except Exception as e:
            print(f"错误: {e}")

if __name__ == "__main__":
    main()