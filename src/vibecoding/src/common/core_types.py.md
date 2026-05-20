# 核心数据类型定义 (core_types.py)

## 文件说明

定义了整个VibeCoding无人机智能控制系统的**核心数据结构和枚举类型**。所有其他模块都依赖于此文件定义的基础类型，是整个系统的基石。

## 主要数据结构

### FlightState (枚举)
飞行状态机，定义了无人机的所有可能状态：

| 状态 | 说明 | 可转换到的状态 |
|------|------|---------------|
| `DISARMED` | 锁桨状态，电机未激活 | ARMED |
| `ARMED` | 解锁状态，电机就绪 | TAKEOFF, DISARMED |
| `TAKEOFF` | 起飞中 | HOVER, EMERGENCY |
| `HOVER` | 悬停中 | MISSION, RETURN_HOME, LANDING, EMERGENCY |
| `MISSION` | 执行任务航线 | HOVER, RETURN_HOME, EMERGENCY |
| `RETURN_HOME` | 返航中 | LANDING, EMERGENCY |
| `LANDING` | 降落中 | DISARMED, HOVER |
| `EMERGENCY` | 紧急停机 | FAULT |
| `FAULT` | 故障状态 | DISARMED |

**状态转换图：**
```
        ┌────────────────────────────────────────┐
        ↓                                        │
    DISARMED ──→ ARMED ──→ TAKEOFF ──→ HOVER ──→ MISSION
        ↑                                        │
        │            ↑                    ↓       │
        │            │                    │       │
        └────── LANDING ← RETURN_HOME ←───┘       │
                                                ↓
                                           EMERGENCY → FAULT
```

### ControlSource (枚举)
控制来源标识，用于追踪当前控制权的归属：

| 来源 | 说明 | 优先级 |
|------|------|--------|
| `RC` | 遥控器手动控制 | 1（最高） |
| `SAFETY` | 安全保护系统接管 | 2 |
| `GCS` | 地面站指令控制 | 3 |
| `AUTO` | 自动任务控制 | 4（最低） |

**优先级说明**：当高优先级控制源激活时，低优先级的指令被忽略。

### HealthStatus (枚举)
健康检查状态等级：

| 状态 | 说明 | 对起飞的影响 |
|------|------|-------------|
| `OK` | 完全正常 | 允许 |
| `WARNING` | 有警告但不影响飞行 | 允许 |
| `ERROR` | 有错误阻止飞行 | 阻止 |
| `CRITICAL` | 严重问题需要立即降落 | 阻止 |
| `UNKNOWN` | 状态未知 | 阻止 |

### SensorData
统一传感器数据结构，存储当前时刻所有传感器的融合数据：

| 字段 | 类型 | 说明 |
|------|------|------|
| `timestamp` | float | 时间戳（秒） |
| `imu_ok` | bool | IMU是否正常 |
| `imu_stable` | bool | IMU数据是否稳定 |
| `lidar_ok` | bool | 激光雷达是否正常 |
| `lidar_range` | float | 激光雷达距离（米） |
| `camera_ok` | bool | 相机是否正常 |
| `gimbal_angle` | tuple | 云台角度(roll, pitch, yaw) |
| `rgb_depth_ok` | bool | RGB-D相机是否正常 |
| `gps_ok` | bool | GPS是否正常 |
| `gps_satellites` | int | GPS卫星数量 |
| `battery_level` | float | 电池电量（%） |
| `battery_voltage` | float | 电池电压（V） |

### FlightMission
飞行任务数据结构：

| 字段 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `waypoints` | list | [] | 航线航点，每个为(x,y,z,yaw) |
| `inspection_points` | list | [] | 巡检点列表 |
| `return_home_altitude` | float | 20.0 | 返航高度（米） |
| `max_flight_time` | float | 1800.0 | 最大飞行时间（秒） |
| `low_battery_threshold` | float | 20.0 | 低电量阈值（%） |
| `lost_signal_timeout` | float | 5.0 | 失联超时时间（秒） |

### HealthReport
健康检查报告：

| 字段 | 类型 | 说明 |
|------|------|------|
| `status` | HealthStatus | 综合健康状态 |
| `motor_ok` | bool | 电机是否正常 |
| `esc_ok` | bool | 电调是否正常 |
| `imu_ok` | bool | IMU是否正常 |
| `communication_ok` | bool | 通信链路是否正常 |
| `storage_ok` | bool | 存储是否正常 |
| `errors` | list | 错误列表（阻止起飞） |
| `warnings` | list | 警告列表（允许起飞但需注意） |
| `timestamp` | float | 检查时间戳 |

### DegradationStrategy
降级策略，当检测到异常时自动应用：

| 字段 | 类型 | 默认值 | 说明 |
|------|------|--------|------|
| `level` | int | 0 | 降级等级(0=正常, 1=降级, 2=紧急) |
| `reason` | str | "" | 降级原因描述 |
| `max_speed` | float | 5.0 | 最大允许速度（m/s） |
| `max_altitude` | float | 30.0 | 最大允许高度（米） |
| `position_hold_only` | bool | False | 是否只能保持位置 |
| `safety_landing_required` | bool | False | 是否需要安全降落 |

**降级策略级别：**
- Level 0（正常）：无限制
- Level 1（降级）：限制速度、限制高度
- Level 2（紧急）：保持位置、必须安全降落

## 使用示例

```python
from vibecoding.src.common.core_types import (
    FlightState, ControlSource, HealthStatus, 
    HealthReport, FlightMission, DegradationStrategy
)

# 创建健康报告
report = HealthReport()
report.status = HealthStatus.WARNING
report.errors.append("GPS信号漂移")
report.warnings.append("IMU数据不稳定")

# 检查是否可以起飞
if report.status in [HealthStatus.OK, HealthStatus.WARNING]:
    print("可以起飞")
else:
    print("禁止起飞")

# 创建任务
mission = FlightMission(
    waypoints=[(0, 0, 5, 0), (10, 0, 5, 0), (10, 10, 5, 0)],
    return_home_altitude=20.0
)

# 创建降级策略
strategy = DegradationStrategy(
    level=1,
    reason="检测到中等风扰",
    max_speed=3.0,
    max_altitude=20.0
)
```

## 依赖关系

```
core_types.py (基础定义)
    ├── health_check_node.py (使用 FlightState, HealthStatus, HealthReport, DegradationStrategy)
    ├── flight_control_node.py (使用 FlightState, ControlSource, FlightMission)
    ├── sensor_sync_node.py (使用 SensorData)
    ├── gimbal_controller_node.py (定义 GimbalMode)
    └── lights_control_node.py (定义 LightMode)
```

## 注意事项

- 修改此文件可能影响所有依赖模块
- 新增枚举值需要同步更新相关模块
- 默认阈值可能需要根据实际硬件调整