# 健康检查模块 (health_check_node.py)

## 文件说明

无人机健康检查节点，负责**起飞前自动检查**和**飞行中持续监控**。通过订阅传感器数据，实现对电机、电调、IMU、通信、存储等关键系统的健康状态评估，并在异常时触发相应的保护措施。

## 主要类

### HealthCheckNode(Node)
健康检查主节点

#### 构造函数参数
无

#### 核心属性
- `imu_buffer` - IMU数据缓冲（最多100条）
- `battery_buffer` - 电池数据缓冲（最多20条）
- `gps_buffer` - GPS数据缓冲（最多50条）
- `health_report` - 当前健康报告
- `is_flying` - 是否处于飞行状态

#### 关键阈值配置
```python
IMU_STABLE_THRESHOLD = 0.5     # rad/s, 角速度标准差阈值
BATTERY_MIN_VOLTAGE = 10.0     # V, 电池最低电压
BATTERY_MIN_LEVEL = 20.0       # %, 电池最低电量
GPS_MIN_SATELLITES = 6        # 最小卫星数
LIDAR_MIN_RANGE = 0.3         # m, 激光雷达最小测距
LIDAR_MAX_RANGE = 100.0       # m, 激光雷达最大测距
```

## 核心方法

### preflight_checks() -> HealthReport
**起飞前检查**，在每次起飞前调用，检查以下项目：
1. **电机检查** - 验证电机解锁状态
2. **电调检查** - 验证电调响应
3. **IMU检查** - 通过统计分析判断IMU数据稳定性
4. **GPS检查** - 验证GPS信号漂移
5. **通信链路检查** - 通过heartbeat检测连接
6. **存储检查** - 验证日志存储能力

**返回**: HealthReport对象，包含status、errors、warnings

### in_flight_monitor() -> DegradationStrategy
**飞行中监控**，在飞行过程中持续调用：
1. **风扰检测** - 通过IMU角速度方差判断（>2.0 rad/s为强风扰）
2. **姿态漂移检测** - 检测roll/pitch是否超过45度
3. **定位质量检测** - 通过里程计协方差判断
4. **电池检查** - 检测电量是否低于阈值

**返回**: DegradationStrategy降级策略对象

### periodic_check()
**定时健康检查**，每0.5秒执行一次：
- 飞行中调用 `in_flight_monitor()`
- 非飞行状态调用 `preflight_checks()`

## 订阅的话题

| 话题名 | 类型 | 说明 |
|--------|------|------|
| `/livox/imu_rect` | Imu | 校正后的IMU数据 |
| `/mavros/imu/data_raw` | Imu | 飞控原始IMU数据 |
| `/mavros/battery/status` | BatteryState | 电池状态 |
| `/mavros/global_position/global` | NavSatFix | GPS定位 |
| `/px4_msgs/vehicle_status` | VehicleStatus | PX4飞控状态 |
| `/Odometry` | PoseStamped | 里程计（定位质量） |

## 发布的话题

| 话题名 | 类型 | 说明 |
|--------|------|------|
| `/vibecoding/health_status` | String | 健康状态字符串 |
| `/vibecoding/fault_report` | String | 故障报告（降级策略） |
| `/vibecoding/can_takeoff` | Bool | 是否允许起飞 |

## 使用示例

```bash
# 手动触发健康检查
ros2 topic pub /vibecoding/health_check_trigger std_msgs/Empty "{}"

# 监听健康状态
ros2 topic echo /vibecoding/health_status

# 监听起飞许可
ros2 topic echo /vibecoding/can_takeoff
```

## 降级策略级别

| 级别 | 条件 | 策略 |
|------|------|------|
| 0 | 正常 | 无限制 |
| 1 | 中等风扰 (std>1.0) | 限速3.0 m/s |
| 2 | 强风扰/姿态异常/低电量 | 保持位置 + 需要安全降落 |

## 注意事项

- 起飞前必须通过preflight_checks()检查
- 飞行中每0.5秒进行一次周期性检查
- 任何ERROR级别的问题都会阻止起飞
- 紧急情况自动触发EMERGENCY状态