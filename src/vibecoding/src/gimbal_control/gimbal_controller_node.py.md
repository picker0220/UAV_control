# 云台与相机控制模块 (gimbal_controller_node.py)

## 文件说明

云台控制节点，负责管理无人机云台和相机的姿态控制。支持**俯仰角控制**、**定点观察**、**巡检跟拍**、**视角预设**等多种工作模式。通过与飞控的mount_control话题交互实现云台控制。

## 主要类

### GimbalMode (枚举)
云台工作模式：
- `MANUAL` - 手动控制模式
- `AUTO_FOLLOW` - 自动跟随模式（锁定目标）
- `PATROL` - 巡检模式（按预设轨迹）
- `POINT_OBSERVE` - 定点观察模式
- `TRACKING` - 跟拍模式（持续跟踪移动目标）

### GimbalControllerNode(Node)
云台控制主节点

#### 核心属性
- `gimbal_mode` - 当前云台模式
- `current_angle` - 当前角度(roll, pitch, yaw) 度
- `target_angle` - 目标角度(roll, pitch, yaw) 度
- `is_stabilized` - 是否启用画面稳定
- `presets` - 预设视角字典
- `patrol_speed` - 巡检速度（度/秒）

#### 预设视角
```python
'level'     # 水平视角 (0, 0, 0)
'down30'    # 下倾30度 (0, -30, 0)
'down45'    # 下倾45度 (0, -45, 0)
'down60'    # 下倾60度 (0, -60, 0)
'front30'   # 前倾30度 (0, 30, 0)
```

## 核心方法

### set_pitch_angle(angle: float)
设置俯仰角（度），切换到手动模式

### apply_preset(name: str)
应用预设视角：
- `level` - 水平
- `down30/down45/down60` - 下倾
- `front30` - 前倾

### start_patrol_mode() / stop_patrol_mode()
启动/停止巡检模式，巡检点序列：
```
level → down30 → down45 → down60 → down45 → down30 → level
```

### execute_patrol()
执行巡检：
1. 计算到当前目标角度的距离
2. 距离<2度认为到达
3. 切换到下一巡检点
4. 循环执行

### send_mount_control()
发送云台控制命令到飞控：
- 模式2（角度模式）
- 设置pitch、yaw、roll角度

## 云台控制协议

使用 MAVLink Mount Control 协议：
- Topic: `/mavros/mount_control/mount_cmd`
- 模式: MAV_MOUNT_MODE_NEUTRAL (2)

## 订阅的话题

| 话题名 | 类型 | 说明 |
|--------|------|------|
| `/mavros/mount_control/orientation` | PoseStamped | 云台角度反馈（四元数） |
| `/vibecoding/gimbal/pitch_command` | Float64 | 俯仰角命令（弧度） |
| `/vibecoding/gimbal/preset_command` | String | 预设视角命令 |
| `/vibecoding/gimbal/target_pose` | PoseStamped | 目标姿态（定点观察） |
| `/vibecoding/gimbal/track_enable` | Bool | 跟踪使能 |

## 发布的话题

| 话题名 | 类型 | 说明 |
|--------|------|------|
| `/mavros/mount_control/mount_cmd` | MountControl | 云台控制命令 |
| `/vibecoding/gimbal/angle` | PoseStamped | 当前云台角度 |
| `/vibecoding/camera/mode` | String | 相机模式状态 |

## 命令协议

| 命令 | 说明 |
|------|------|
| `level` | 切换到水平视角 |
| `down30/down45/down60` | 切换到指定下倾角度 |
| `patrol_start` | 开始巡检模式 |
| `patrol_stop` | 停止巡检模式 |
| `follow_start` | 开始自动跟随 |
| `follow_stop` | 停止自动跟随 |

## 使用示例

```bash
# 设置俯仰角为-45度
ros2 topic pub /vibecoding/gimbal/pitch_command std_msgs/Float64 "data: -0.785"

# 切换到预设视角 down45
ros2 topic pub /vibecoding/gimbal/preset_command std_msgs/String "data: down45"

# 开始巡检
ros2 topic pub /vibecoding/gimbal/preset_command std_msgs/String "data: patrol_start"

# 停止巡检
ros2 topic pub /vibecoding/gimbal/preset_command std_msgs/String "data: patrol_stop"

# 启用跟踪
ros2 topic pub /vibecoding/gimbal/track_enable std_msgs/Bool "data: true"
```

## 角度转换

### 四元数转欧拉角 (quaternion_to_euler)
```python
输入: x, y, z, w (四元数)
输出: roll, pitch, yaw (弧度)
```

### 欧拉角转四元数 (euler_to_quaternion)
```python
输入: roll, pitch, yaw (弧度)
输出: x, y, z, w (四元数)
```

## 注意事项

- 云台控制需要飞控支持mount_control
- 角度反馈来自飞控，可能有延迟
- 巡检模式下自动循环执行
- 定点观察需要目标3D位置信息