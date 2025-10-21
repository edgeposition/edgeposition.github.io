# 快速开始指南

## 1. 安装依赖

```bash
pip install -r requirements.txt
```

## 2. 运行方式

### 方式一：使用启动脚本（推荐）

```bash
# 模拟器模式（无需硬件）
python run_slam.py --mode sim

# 实际硬件模式
python run_slam.py --mode real --port COM9

# 自定义参数
python run_slam.py --mode real --port /dev/ttyUSB0 --baud 115200 --particles 150
```

### 方式二：直接运行

```bash
# 模拟器测试
python test_slam_simulator.py

# 实际系统
python slam_mapping.py
```

## 3. 参数配置

编辑 `config.py` 文件修改系统参数：

```python
# 串口配置
SERIAL_CONFIG = {
    'port': 'COM9',        # 修改为你的串口号
    'baud_rate': 115200,   # 修改波特率
}

# SLAM参数
SLAM_CONFIG = {
    'num_particles': 100,   # 粒子数量，影响精度和性能
    'motion_noise': 0.1,    # 运动噪声，根据实际情况调整
}
```

## 4. 系统界面

运行后会显示两个窗口：
- **左窗口**：占用栅格地图（黑色=障碍物，白色=自由空间，灰色=未知）
- **右窗口**：粒子分布和机器人轨迹（蓝点=粒子，红线=轨迹，红点=当前位置）

## 5. 常见问题

### 串口连接失败
```bash
# Windows: 检查设备管理器中的COM端口号
# Linux: 检查权限和设备文件
sudo chmod 666 /dev/ttyUSB0
```

### 地图质量差
- 增加粒子数量：`--particles 200`
- 调整噪声参数：编辑 `config.py` 中的 `motion_noise` 和 `sensor_noise`
- 确保激光雷达数据质量良好

### 性能问题
- 减少粒子数量：`--particles 50`
- 降低地图分辨率：`--resolution 4`
- 关闭调试输出：在 `config.py` 中设置 `print_stats: False`

## 6. 数据格式

系统自动解析以下数据协议：

```
数据头: 0x5A 0xA5
时间戳: 2字节 (高字节在前)
车头角度: 2字节 (需除以64.0)
行驶距离: 4字节 (高字节在前，单位mm)
忙碌状态: 1字节 (0x01=忙，0x00=空闲)
激光点数: 2字节 (高字节在前)

每个激光点:
信号强度: 1字节
角度: 2字节 (需除以64.0，单位度)
距离: 2字节 (需除以4.0，单位mm)
```

## 7. 停止系统

按 `Ctrl+C` 停止系统运行。