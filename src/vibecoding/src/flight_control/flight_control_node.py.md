# 飞行控制与任务管理模块 (flight_control_node.py)

## 文件说明

无人机飞行控制节点，核心功能是管理飞行状态机并执行各类飞行命令。支持**一键起飞/降落**、**定点悬停**、**任务航线飞行**、**失联返航**、**低电量返航**、**紧急停机**等操作。同时支持**遥控器**、**地面站**、**自动任务**三种控制来源的切换。

## 主要类

### FlightControlNode(Node)
飞行控制主节点

#### 状态机
```
DISARMED → ARMED → TAKEOFF → HOVER/MISSION → RETURN_HOME → LANDING
                                      ↓
                                  EMERGENCY
                                      ↓
                                   FAULT
```

#### 核心属性
- `flight_state` - 当前飞行状态 (FlightState枚举)
- `control_source` - 当前控制来源 (ControlSource枚举)
- `current_mission` - 当前任务 (FlightMission对象)
- `current_waypoint_index` - 当前航点索引
- `home_position` - 返航点位置

#### 控制阈值
```python
HOVER_ALTITUDE = 3.0        # 悬停高度（米）
RTL_ALTITUDE = 20.0         # 返航高度（米）
LOST_SIGNAL_TIMEOUT = 5.0   # 失联超时（秒）
LOW_BATTERY_THRESHOLD = 20.0 # 低电量阈值（%）
```

## 核心方法

### request_takeoff(target_altitude: float = None) -> bool
**一键起飞**，执行以下操作：
1. 调用 HealthCheckNode 进行起飞前检查
2. 检查通过后发送 VehicleCommand.VEHICLE_CMD_NAV_TAKEOFF
3. 状态切换到 TAKEOFF

**参数**: target_altitude - 目标高度，默认使用HOVER_ALTITUDE

**返回**: True-成功, False-检查未通过

### request_land()
**一键降落**，发送 Land 命令，状态切换到 LANDING

### request_hover()
**定点悬停**，获取当前位置作为悬停目标，发送 TrajectorySetpoint，状态切换到 HOVER

### load_mission(waypoints: list)
**加载任务航线**：
- 设置航点列表
- 重置航点索引为0
- 状态切换到 MISSION

### execute_mission()
**执行当前任务**：
1. 获取当前航点
2. 发送位置设定点
3. 检测是否到达（距离<1m）
4. 到达后切换到下一航点
5. 所有航点完成后触发返航

### pause_mission() / resume_mission()
**暂停/继续任务**，仅在 HOVER 状态下有效

### request_return_home()
**失联返航**：
- 检查home位置是否设置
- 发送 VehicleCommand.VEHICLE_CMD_NAV_RETURN_TO_LAUNCH
- 状态切换到 RETURN_HOME

### check_lost_signal() -> bool
**检查失联**：判断控制信号超时（默认5秒）

### check_low_battery() -> bool
**检查低电量**：判断电池电量是否低于阈值（默认20%）

### trigger_emergency_stop()
**紧急停机**：发送 disarm 命令，状态切换到 EMERGENCY

## 控制循环 (control_loop)

每0.1秒执行一次的主循环：
1. 检查失联信号 → 超时则返航
2. 检查电池电量 → 低电量则返航
3. 执行任务（如果处于MISSION状态）

## 订阅的话题

| 话题名 | 类型 | 说明 |
|--------|------|------|
| `/mavros/state` | State | MAVROS状态 |
| `/mavros/extended_state` | ExtendedState | 扩展状态 |
| `/mavros/home_position/home` | HomePosition | Home位置 |
| `/px4_msgs/vehicle_status` | VehicleStatus | PX4飞控状态 |
| `/mavros/local_position/odom` | Odometry | 本地位置里程计 |
| `/vibecoding/safety_override` | Bool | 安全覆盖（触发紧急停机） |
| `/vibecoding/mission_command` | String | 任务命令 |

## 发布的话题

| 话题名 | 类型 | 说明 |
|--------|------|------|
| `/px4_msgs/vehicle_command` | VehicleCommand | 飞控命令 |
| `/px4_msgs/trajectory_setpoint` | TrajectorySetpoint | 轨迹设定点 |
| `/vibecoding/flight_state` | String | 飞行状态 |

## 任务命令列表

| 命令 | 说明 |
|------|------|
| `takeoff` | 请求起飞 |
| `land` | 请求降落 |
| `rtl` | 请求返航 |
| `hover` | 请求悬停 |
| `pause` | 暂停任务 |
| `resume` | 继续任务 |

## 使用示例

```bash
# 请求起飞
ros2 topic pub /vibecoding/mission_command std_msgs/String "data: takeoff"

# 请求降落
ros2 topic pub /vibecoding/mission_command std_msgs/String "data: land"

# 请求悬停
ros2 topic pub /vibecoding/mission_command std_msgs/String "data: hover"

# 请求返航
ros2 topic pub /vibecoding/mission_command std_msgs/String "data: rtl"

# 监听飞行状态
ros2 topic echo /vibecoding/flight_state
```

## 注意事项

- 起飞前必须通过健康检查
- 失联后5秒自动返航
- 低电量（<20%）自动返航
- 紧急停机优先级最高
- 支持中途暂停/继续任务