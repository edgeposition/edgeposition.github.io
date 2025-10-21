#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
SLAM系统配置文件
"""

# 串口配置
SERIAL_CONFIG = {
    'port': 'COM9',        # 串口号 (Windows: COM9, Linux: /dev/ttyUSB0)
    'baud_rate': 115200,   # 波特率
    'timeout': 1,          # 超时时间(秒)
}

# 地图配置
MAP_CONFIG = {
    'size': 1200,          # 地图尺寸 (cm)
    'resolution': 2,       # 地图分辨率 (cm/pixel)
    'center_x': 600,       # 地图中心X坐标 (cm)
    'center_y': 600,       # 地图中心Y坐标 (cm)
}

# SLAM算法配置
SLAM_CONFIG = {
    'num_particles': 100,           # 粒子数量
    'motion_noise': 0.1,            # 运动噪声标准差
    'sensor_noise': 5.0,            # 传感器噪声标准差
    'resample_threshold': 0.5,      # 重采样阈值
    'min_distance': 10,             # 最小有效距离 (mm)
    'max_distance': 5000,           # 最大有效距离 (mm)
}

# 地图更新配置
MAP_UPDATE_CONFIG = {
    'occupied_threshold': 0.7,      # 占用阈值
    'free_threshold': 0.3,          # 自由空间阈值
    'occupied_update': 0.1,         # 占用更新步长
    'free_update': 0.05,            # 自由空间更新步长
    'unknown_value': 0.5,           # 未知区域初始值
}

# 可视化配置
VISUALIZATION_CONFIG = {
    'update_rate': 10,              # 更新频率 (Hz)
    'path_length_limit': 1000,      # 轨迹长度限制
    'particle_alpha': 0.5,          # 粒子透明度
    'particle_size': 1,             # 粒子大小
    'robot_size': 50,               # 机器人标记大小
    'path_width': 2,                # 轨迹线宽度
}

# 数据处理配置
DATA_CONFIG = {
    'buffer_size': 1024,            # 串口缓冲区大小
    'queue_size': 100,              # 数据队列大小
    'angle_sort': True,             # 是否按角度排序
    'data_validation': True,        # 是否进行数据校验
}

# 性能配置
PERFORMANCE_CONFIG = {
    'use_threading': True,          # 是否使用多线程
    'thread_priority': 'normal',    # 线程优先级
    'memory_limit': 512,            # 内存限制 (MB)
    'cpu_limit': 80,                # CPU使用限制 (%)
}

# 调试配置
DEBUG_CONFIG = {
    'enable_debug': False,          # 是否启用调试模式
    'log_level': 'INFO',            # 日志级别
    'save_data': False,             # 是否保存原始数据
    'save_map': False,              # 是否保存地图数据
    'print_stats': True,            # 是否打印统计信息
}

# 模拟器配置 (用于测试)
SIMULATOR_CONFIG = {
    'update_rate': 10,              # 模拟数据更新频率 (Hz)
    'linear_velocity': 50,          # 线速度 (mm/s)
    'angular_velocity': 0.2,        # 角速度 (rad/s)
    'noise_level': 2.0,             # 噪声级别 (mm)
    'environment': 'room',          # 环境类型
}

# 获取配置的便捷函数
def get_config(config_name):
    """获取指定配置"""
    configs = {
        'serial': SERIAL_CONFIG,
        'map': MAP_CONFIG,
        'slam': SLAM_CONFIG,
        'map_update': MAP_UPDATE_CONFIG,
        'visualization': VISUALIZATION_CONFIG,
        'data': DATA_CONFIG,
        'performance': PERFORMANCE_CONFIG,
        'debug': DEBUG_CONFIG,
        'simulator': SIMULATOR_CONFIG,
    }
    return configs.get(config_name, {})

def update_config(config_name, updates):
    """更新配置"""
    global SERIAL_CONFIG, MAP_CONFIG, SLAM_CONFIG
    global MAP_UPDATE_CONFIG, VISUALIZATION_CONFIG, DATA_CONFIG
    global PERFORMANCE_CONFIG, DEBUG_CONFIG, SIMULATOR_CONFIG
    
    config_map = {
        'serial': SERIAL_CONFIG,
        'map': MAP_CONFIG,
        'slam': SLAM_CONFIG,
        'map_update': MAP_UPDATE_CONFIG,
        'visualization': VISUALIZATION_CONFIG,
        'data': DATA_CONFIG,
        'performance': PERFORMANCE_CONFIG,
        'debug': DEBUG_CONFIG,
        'simulator': SIMULATOR_CONFIG,
    }
    
    if config_name in config_map:
        config_map[config_name].update(updates)
        return True
    return False