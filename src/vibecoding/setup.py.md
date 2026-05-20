# VibeCoding Python包配置 (setup.py)

## 文件说明

Python包的setuptools配置文件，定义了包的元数据、入口点和数据文件。是ROS2 ament_python构建系统的核心配置文件。

## 配置详解

### 包信息

```python
name = 'vibecoding'
version = '1.0.0'
```

### 数据文件

```python
data_files = [
    ('share/ament_index/resource_index/packages', ['resource/' + 'vibecoding']),
    ('share/vibecoding/launch', ['launch/vibecoding_launch.py']),
]
```

| 路径 | 内容 | 说明 |
|------|------|------|
| `share/ament_index/resource_index/packages` | `resource/vibecoding` | 资源索引文件 |
| `share/vibecoding/launch` | `launch/vibecoding_launch.py` | 启动文件 |

### 入口点 (console_scripts)

每个入口点定义了一个可执行的命令行工具：

```python
entry_points = {
    'console_scripts': [
        'health_check_node = vibecoding.src.health_check.health_check_node:main',
        'sensor_sync_node = vibecoding.src.sensor_fusion.sensor_sync_node:main',
        'flight_control_node = vibecoding.src.flight_control.flight_control_node:main',
        'gimbal_controller_node = vibecoding.src.gimbal_control.gimbal_controller_node:main',
        'lights_control_node = vibecoding.src.lights_control.lights_control_node:main',
        'semi_autonomous_patrol_node = vibecoding.src.semi_autonomous.semi_autonomous_patrol_node:main',
    ],
}
```

## 运行命令对照表

| 命令 | 对应节点 | 说明 |
|------|---------|------|
| `ros2 run vibecoding health_check_node` | HealthCheckNode | 健康检查 |
| `ros2 run vibecoding sensor_sync_node` | SensorSyncNode | 传感器融合 |
| `ros2 run vibecoding flight_control_node` | FlightControlNode | 飞行控制 |
| `ros2 run vibecoding gimbal_controller_node` | GimbalControllerNode | 云台控制 |
| `ros2 run vibecoding lights_control_node` | LightControllerNode | 灯光控制 |
| `ros2 run vibecoding semi_autonomous_patrol_node` | SemiAutonomousPatrolNode | 半自动巡检 |

## 构建流程

```bash
# 1. 进入工作空间
cd ~/fastlio_ws

# 2. 构建vibecoding包
colcon build --packages-select vibecoding

# 3. 加载环境
source install/setup.bash

# 4. 运行节点
ros2 run vibecoding health_check_node
```

## 目录结构

构建后生成的目录结构：

```
install/vibecoding/
├── lib/
│   └── vibecoding/
│       ├── health_check_node          # 健康检查可执行文件
│       ├── sensor_sync_node           # 传感器融合可执行文件
│       ├── flight_control_node        # 飞行控制可执行文件
│       ├── gimbal_controller_node     # 云台控制可执行文件
│       ├── lights_control_node        # 灯光控制可执行文件
│       └── semi_autonomous_patrol_node # 半自动巡检可执行文件
└── share/
    └── vibecoding/
        └── launch/
            └── vibecoding_launch.py  # 启动文件
```

## 注意事项

- 入口点的模块路径相对于 `src/` 目录
- 每个节点的 `main()` 函数是程序入口
- data_files 确保启动文件被正确安装
- 修改setup.py后需要重新构建包