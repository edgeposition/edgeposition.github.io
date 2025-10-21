#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
SLAM系统启动脚本
"""

import argparse
import sys
from slam_mapping import RealTimeSLAM
from test_slam_simulator import SLAMSimulator
from config import update_config

def parse_arguments():
    """解析命令行参数"""
    parser = argparse.ArgumentParser(description='实时SLAM建图系统')
    
    parser.add_argument(
        '--mode', 
        choices=['real', 'sim'], 
        default='real',
        help='运行模式: real=实际硬件, sim=模拟器 (默认: real)'
    )
    
    parser.add_argument(
        '--port', 
        type=str, 
        default=None,
        help='串口号 (例如: COM9 或 /dev/ttyUSB0)'
    )
    
    parser.add_argument(
        '--baud', 
        type=int, 
        default=None,
        help='波特率 (默认: 115200)'
    )
    
    parser.add_argument(
        '--particles', 
        type=int, 
        default=None,
        help='粒子数量 (默认: 100)'
    )
    
    parser.add_argument(
        '--map-size', 
        type=int, 
        default=None,
        help='地图尺寸 cm (默认: 1200)'
    )
    
    parser.add_argument(
        '--resolution', 
        type=int, 
        default=None,
        help='地图分辨率 cm/pixel (默认: 2)'
    )
    
    return parser.parse_args()

def update_configs(args):
    """根据命令行参数更新配置"""
    
    # 更新串口配置
    if args.port or args.baud:
        serial_updates = {}
        if args.port:
            serial_updates['port'] = args.port
        if args.baud:
            serial_updates['baud_rate'] = args.baud
        update_config('serial', serial_updates)
    
    # 更新SLAM配置
    if args.particles:
        update_config('slam', {'num_particles': args.particles})
    
    # 更新地图配置
    if args.map_size or args.resolution:
        map_updates = {}
        if args.map_size:
            map_updates['size'] = args.map_size
        if args.resolution:
            map_updates['resolution'] = args.resolution
        update_config('map', map_updates)

def main():
    """主函数"""
    print("实时SLAM建图系统")
    print("=" * 50)
    
    # 解析命令行参数
    args = parse_arguments()
    
    # 更新配置
    update_configs(args)
    
    try:
        if args.mode == 'sim':
            print("启动模拟器模式...")
            simulator = SLAMSimulator()
            simulator.run()
        else:
            print("启动实际硬件模式...")
            from config import get_config
            serial_config = get_config('serial')
            
            slam_system = RealTimeSLAM(
                port=serial_config['port'],
                baud_rate=serial_config['baud_rate']
            )
            slam_system.run()
            
    except KeyboardInterrupt:
        print("\n用户中断，正在退出...")
    except Exception as e:
        print(f"系统错误: {e}")
        import traceback
        traceback.print_exc()
        sys.exit(1)
    finally:
        print("系统已停止")

if __name__ == "__main__":
    main()