#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
SLAM系统启动脚本
提供简单的命令行接口
"""

import argparse
import sys
from real_time_slam import SLAMSystem

def main():
    parser = argparse.ArgumentParser(description='实时SLAM建图系统')
    parser.add_argument('--port', default='COM9', help='串口号 (默认: COM9)')
    parser.add_argument('--baud', type=int, default=115200, help='波特率 (默认: 115200)')
    parser.add_argument('--map-size', type=int, default=1200, help='地图尺寸cm (默认: 1200)')
    parser.add_argument('--resolution', type=float, default=1.0, help='地图分辨率cm/pixel (默认: 1.0)')
    
    args = parser.parse_args()
    
    print("=" * 50)
    print("实时SLAM建图系统")
    print("=" * 50)
    print(f"串口: {args.port}")
    print(f"波特率: {args.baud}")
    print(f"地图尺寸: {args.map_size}cm")
    print(f"地图分辨率: {args.resolution}cm/pixel")
    print("=" * 50)
    
    try:
        # 创建SLAM系统
        slam = SLAMSystem(
            port=args.port,
            baud_rate=args.baud,
            map_size=args.map_size
        )
        
        # 设置地图分辨率
        slam.map_resolution = args.resolution
        slam.map_width = int(args.map_size / args.resolution)
        slam.map_height = int(args.map_size / args.resolution)
        import numpy as np
        slam.occupancy_map = np.zeros((slam.map_height, slam.map_width), dtype=np.float32)
        
        print("启动SLAM系统...")
        print("按Ctrl+C停止程序")
        print("=" * 50)
        
        slam.start()
        
    except KeyboardInterrupt:
        print("\n正在停止SLAM系统...")
        slam.stop()
        print("SLAM系统已停止")
    except Exception as e:
        print(f"错误: {e}")
        sys.exit(1)

if __name__ == "__main__":
    main()