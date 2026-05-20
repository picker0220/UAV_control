# VibeCoding 统一启动文件 (vibecoding_launch.py)

## 文件说明

VibeCoding无人机智能控制系统的统一启动文件，用于同时启动所有核心节点。通过一个launch文件即可部署完整的无人机控制系统。

## 启动的节点列表

| 节点名 | 包名 | 说明 |
|--------|------|------|
| `health_check` | vibecoding | 健康检查节点 |
| `sensor_sync` | vibecoding | 传感器融合节点 |
| `flight_control` | vibecoding | 飞行控制节点 |
| `gimbal_controller` | vibecoding | 云台控制节点 |
| `lights_control` | vibecoding | 灯光控制节点 |
| `semi_autonomous_patrol` | vibecoding | 半自动巡检节点 |

## 启动参数

| 参数 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `use_sim_time` | bool | False | 是否使用仿真时间 |

## 启动命令

```bash
# 启动所有节点
ros2 launch vibecoding vibecoding_launch.py

# 使用仿真时间
ros2 launch vibecoding vibecoding_launch.py use_sim_time:=true

# 查看节点列表
ros2 node list

# 查看所有话题
ros2 topic list
```

## 节点启动顺序

启动顺序按照依赖关系排列：

1. **health_check** - 最先启动，健康检查是所有操作的前置条件
2. **sensor_sync** - 传感器融合，为其他节点提供统一数据
3. **flight_control** - 飞行控制，依赖健康检查和传感器数据
4. **gimbal_controller** - 云台控制，独立运行
5. **lights_control** - 灯光控制，独立运行
6. **semi_autonomous_patrol** - 半自动巡检，依赖飞行控制

## 话题依赖关系图

```
                    ┌─────────────────┐
                    │  health_check   │
                    │ /vibecoding/    │
                    │  can_takeoff    │
                    └────────┬────────┘
                             ↓
┌─────────────┐    ┌─────────────────┐    ┌─────────────────┐
│ livox_driver │───→│  sensor_sync    │───→│  flight_control │
│ /livox/imu   │    │ /vibecoding/    │    │ /vibecoding/    │
│ /livox/lidar │    │  synced/*       │    │  flight_state   │
└─────────────┘    └─────────────────┘    └────────┬────────┘
                                                    ↓
                    ┌─────────────────┐    ┌─────────────────┐
                    │     oak相机     │    │  semi_autonomous│
                    │ /oak/rgb/*      │    │ /vibecoding/    │
                    │ /oak/depth/*    │    │  patrol/*       │
                    └────────┬────────┘    └────────┬────────┘
                             ↓                      ↓
                    ┌─────────────────┐    ┌─────────────────┐
                    │gimbal_controller│    │gimbal_controller│
                    │ /vibecoding/    │←───│  target_pose    │
                    │ gimbal/*        │    └─────────────────┘
                    └─────────────────┘
                             ↑
                    ┌─────────────────┐
                    │lights_control  │
                    │ /vibecoding/    │
                    │ lights/*        │
                    └─────────────────┘
```

## 快速验证

启动后可通过以下命令验证各节点状态：

```bash
# 1. 检查节点运行状态
ros2 node list
# 预期输出:
# /health_check
# /sensor_sync
# /flight_control
# /gimbal_controller
# /lights_control
# /semi_autonomous_patrol

# 2. 检查话题发布
ros2 topic list | grep vibecoding
# 预期输出包含:
# /vibecoding/health_status
# /vibecoding/can_takeoff
# /vibecoding/synced/imu
# /vibecoding/synced/cloud
# /vibecoding/flight_state

# 3. 检查健康状态
ros2 topic echo /vibecoding/health_status

# 4. 请求起飞
ros2 topic pub /vibecoding/mission_command std_msgs/String "data: takeoff"
```

## 单独启动某个节点

如需单独调试某个节点，可以：

```bash
# 仅启动健康检查节点
ros2 run vibecoding health_check_node

# 仅启动飞行控制节点
ros2 run vibecoding flight_control_node

# 仅启动云台控制节点
ros2 run vibecoding gimbal_controller_node
```

## 参数配置

可通过YAML文件或launch参数覆盖默认配置：

```yaml
# config/vibecoding.yaml
/**:
  ros__parameters:
    health_check:
      imu_stable_threshold: 0.5
      battery_min_voltage: 10.0
    flight_control:
      hover_altitude: 3.0
      rtl_altitude: 20.0
```

启动时加载：
```bash
ros2 launch vibecoding vibecoding_launch.py params_file:=config/vibecoding.yaml
```

## 注意事项

- 所有节点需要在ROS2环境下运行
- 飞控相关话题需要mavros和px4驱动支持
- 相机话题需要OAK相机驱动支持
- 激光雷达话题需要Livox驱动支持