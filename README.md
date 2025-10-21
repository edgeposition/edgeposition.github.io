# 实时SLAM建图系统

基于串口激光雷达数据的实时SLAM建图系统，使用粒子滤波算法实现同时定位与地图构建。

## 功能特性

- **实时数据处理**: 从串口接收激光雷达数据并实时解析
- **粒子滤波SLAM**: 使用粒子滤波算法进行机器人定位和地图构建
- **占用栅格地图**: 生成1200x1200cm的占用栅格地图
- **实时可视化**: 双窗口显示地图和机器人轨迹
- **数据协议解析**: 完整支持指定的数据协议格式
- **角度排序**: 自动对激光雷达数据按角度排序

## 数据协议

系统支持以下数据协议格式：

### 数据头 (13字节)
- 数据头: 2字节 (0x5A 0xA5)
- 时间戳: 2字节 (高字节在前)
- 车头朝向角度: 2字节 (需除以64.0，单位度)
- 总行驶距离: 4字节 (高字节在前，单位mm)
- 忙碌状态: 1字节 (0x01=忙，0x00=空闲)
- 激光点数: 2字节 (高字节在前)

### 雷达数据结构体 (5字节/点)
- 信号强度: 1字节
- 角度: 2字节 (需除以64.0，单位度)
- 距离: 2字节 (需除以4.0，单位mm)

## 安装依赖

```bash
pip install -r requirements.txt
```

## 使用方法

### 1. 实际硬件运行

```python
from slam_mapping import RealTimeSLAM

# 修改串口参数
PORT = 'COM9'  # Windows
# PORT = '/dev/ttyUSB0'  # Linux

# 创建并运行SLAM系统
slam_system = RealTimeSLAM(port=PORT)
slam_system.run()
```

### 2. 模拟测试运行

```bash
python test_slam_simulator.py
```

## 系统架构

### 核心组件

1. **LidarDataParser**: 数据协议解析器
   - 解析串口数据包
   - 处理数据头和雷达点数据
   - 容错处理和数据校验

2. **ParticleFilterSLAM**: 粒子滤波SLAM算法
   - 粒子预测和更新
   - 权重计算和重采样
   - 占用栅格地图更新

3. **SLAMVisualizer**: 实时可视化
   - 地图显示
   - 粒子分布显示
   - 机器人轨迹显示

4. **RealTimeSLAM**: 主控制类
   - 串口通信管理
   - 多线程数据处理
   - 系统协调控制

### 算法参数

```python
# 地图参数
MAP_SIZE = 1200          # 地图尺寸 (cm)
MAP_RESOLUTION = 2       # 地图分辨率 (cm/pixel)
GRID_SIZE = 600          # 栅格数量

# SLAM参数
NUM_PARTICLES = 100      # 粒子数量
MOTION_NOISE = 0.1       # 运动噪声
SENSOR_NOISE = 5.0       # 传感器噪声
RESAMPLE_THRESHOLD = 0.5 # 重采样阈值
```

## 性能优化

1. **并行处理**: 使用多线程分离数据接收和处理
2. **高效算法**: 
   - Bresenham直线算法更新地图
   - 向量化计算减少循环
   - 智能重采样避免粒子退化

3. **内存管理**: 
   - 限制轨迹长度
   - 循环缓冲区管理
   - 及时清理无效数据

## 故障排除

### 常见问题

1. **串口连接失败**
   ```
   解决方案：检查串口号和波特率设置
   确认设备连接和驱动安装
   ```

2. **数据解析错误**
   ```
   解决方案：检查数据协议格式
   确认字节序和数据类型
   ```

3. **地图质量差**
   ```
   解决方案：调整传感器噪声参数
   增加粒子数量
   检查激光雷达数据质量
   ```

## 扩展功能

系统支持以下扩展：

1. **多传感器融合**: 添加IMU、编码器等传感器
2. **路径规划**: 集成路径规划算法
3. **地图保存**: 支持地图数据保存和加载
4. **网络通信**: 支持远程监控和控制

## 技术细节

### 坐标系统
- 地图坐标系：以地图中心为原点的笛卡尔坐标系
- 机器人坐标系：以机器人为原点的局部坐标系
- 激光坐标系：以激光雷达为原点的极坐标系

### 数据流程
1. 串口接收原始数据
2. 协议解析提取结构化数据
3. 角度排序和数据预处理
4. 粒子滤波预测和更新
5. 地图更新和可视化

## 文件结构

```
/workspace/
├── slam_mapping.py          # 主SLAM系统
├── test_slam_simulator.py   # 模拟器测试
├── config.py               # 配置文件
├── run_slam.py            # 启动脚本
├── example_usage.py       # 使用示例
├── requirements.txt       # 依赖包
├── README.md             # 详细说明
└── QUICKSTART.md         # 快速开始
```

## 性能建议

### 硬件要求
- **最低配置**: 2GB RAM, 双核CPU
- **推荐配置**: 4GB RAM, 四核CPU
- **高精度模式**: 8GB RAM, 八核CPU

### 参数调优
```python
# 性能优先 (适合嵌入式设备)
NUM_PARTICLES = 50
MAP_RESOLUTION = 4  # 4cm/pixel

# 平衡模式 (默认)
NUM_PARTICLES = 100
MAP_RESOLUTION = 2  # 2cm/pixel

# 精度优先 (适合高性能设备)
NUM_PARTICLES = 300
MAP_RESOLUTION = 1  # 1cm/pixel
```

## 算法原理

### 粒子滤波SLAM
1. **预测步骤**: 根据运动模型预测粒子位置
2. **更新步骤**: 根据激光雷达观测更新粒子权重
3. **重采样**: 根据权重重新采样粒子
4. **地图更新**: 使用最佳估计更新占用栅格地图

### 地图表示
- 使用占用栅格地图 (Occupancy Grid Map)
- 每个栅格存储占用概率 [0, 1]
- 0 = 自由空间, 1 = 障碍物, 0.5 = 未知

### 坐标变换
```python
# 激光点坐标变换
global_x = robot_x + distance * cos(robot_theta + laser_angle)
global_y = robot_y + distance * sin(robot_theta + laser_angle)

# 栅格坐标转换
grid_x = int(global_x / MAP_RESOLUTION)
grid_y = int(global_y / MAP_RESOLUTION)
```

## 许可证

MIT License

## 贡献

欢迎提交Issue和Pull Request来改进系统功能。

### 开发指南
1. Fork本仓库
2. 创建功能分支: `git checkout -b feature-name`
3. 提交更改: `git commit -am 'Add feature'`
4. 推送分支: `git push origin feature-name`
5. 创建Pull Request

### 问题报告
请在Issue中包含以下信息：
- 系统环境 (OS, Python版本)
- 错误信息和堆栈跟踪
- 复现步骤
- 相关配置参数