# 半自动巡检模块 (semi_autonomous_patrol_node.py)

## 文件说明

半自动巡检节点，实现"用户选区域/目标，系统自动完成路径与姿态控制"的智能巡检功能。用户只需在地图上选择巡检目标或区域，系统自动生成航点、控制飞行路径、并协调云台进行跟拍观察。

## 主要类

### InspectionTarget
巡检目标数据结构：
- `id` - 目标唯一ID
- `position` - 位置(x, y, z)
- `priority` - 优先级(0-100)
- `inspection_type` - 巡检类型('point', 'region')
- `visited` - 是否已访问
- `inspected_count` - 已检查次数

### SemiAutonomousPatrolNode(Node)
半自动巡检主节点

#### 核心属性
- `inspection_targets` - 巡检目标列表
- `current_target_index` - 当前目标索引
- `is_patrol_active` - 巡检是否激活
- `is_paused` - 是否暂停
- `auto_control_gimbal` - 是否自动控制云台
- `target_height` - 巡检高度（默认5米）
- `observation_distance` - 观察距离（默认3米）
- `min_target_distance` - 最小目标间距（默认2米）

## 核心方法

### add_target(msg: PoseStamped)
添加单个巡检目标：
1. 从PoseStamped提取位置
2. 创建InspectionTarget对象
3. 添加到目标列表

### region_select(msg: Marker)
区域选择（用户在RViz中画区域）：
1. 从Marker提取区域范围（center + scale）
2. 在区域内生成3x3网格巡检点
3. 所有点高度统一为target_height

### generate_waypoints() -> list
生成航点列表：
- 遍历所有巡检目标
- 转换为(x, y, z, yaw)元组格式

### execute_patrol()
执行巡检主循环：
1. 检查是否激活/暂停
2. 到达所有目标后停止
3. 自动控制云台指向当前目标

### control_gimbal_for_target()
控制云台指向当前巡检目标：
1. 获取当前目标位置
2. 发布到 /vibecoding/gimbal/target_pose
3. 让云台持续跟踪

## 巡检命令

| 命令 | 说明 |
|------|------|
| `start` | 开始巡检 |
| `stop` | 停止巡检 |
| `pause` | 暂停巡检 |
| `resume` | 继续巡检 |
| `skip` | 跳过当前目标 |
| `clear` | 清空所有目标 |

## 工作流程

```
1. 用户选择目标
   ├── 方式1: 点选单个目标 (RViz点击 / 添加航点API)
   └── 方式2: 框选区域 (RViz画方框)
   ↓
2. 系统生成航点
   ├── 计算最优顺序
   └── 发布到飞行控制
   ↓
3. 执行巡检
   ├── 自动飞到目标
   ├── 云台自动跟踪
   └── 到达后继续下一目标
   ↓
4. 巡检完成
   ├── 返航或继续下一轮
   └── 生成巡检报告
```

## 订阅的话题

| 话题名 | 类型 | 说明 |
|--------|------|------|
| `/vibecoding/patrol/add_target` | PoseStamped | 添加单个目标 |
| `/vibecoding/patrol/region_select` | Marker | 区域选择（RViz方框） |
| `/vibecoding/patrol/command` | String | 巡检命令 |
| `/vibecoding/patrol/gimbal_auto` | Bool | 云台自动控制开关 |
| `/Odometry` | PoseStamped | 当前位置 |

## 发布的话题

| 话题名 | 类型 | 说明 |
|--------|------|------|
| `/vibecoding/patrol/waypoints` | Path | 航点路径（RViz可视化） |
| `/vibecoding/patrol/targets_marker` | MarkerArray | 目标标记（RViz显示） |
| `/vibecoding/gimbal/target_pose` | PoseStamped | 云台目标姿态 |
| `/vibecoding/mission_command` | String | 任务命令（转发给flight_control） |
| `/vibecoding/patrol/status` | String | 巡检状态 |

## 状态格式

### 巡检状态 (patrol/status)
```
patrol|{current}|{total}|{visited_count}
例: patrol|2|10|3  # 当前第2个，共10个，已完成3个
```

### 目标标记 (targets_marker)
- 未访问: 橙色球体 (1.0, 0.5, 0.0)
- 当前目标: 黄色球体 (1.0, 1.0, 0.0)
- 已访问: 绿色球体 (0.0, 1.0, 0.0)

## 使用示例

```bash
# 添加单个巡检目标
ros2 topic pub /vibecoding/patrol/add_target geometry_msgs/PoseStamped "{header: {frame_id: map}, pose: {position: {x: 10.0, y: 5.0, z: 5.0}}}"

# 开始巡检
ros2 topic pub /vibecoding/patrol/command std_msgs/String "data: start"

# 暂停巡检
ros2 topic pub /vibecoding/patrol/command std_msgs/String "data: pause"

# 继续巡检
ros2 topic pub /vibecoding/patrol/command std_msgs/String "data: resume"

# 跳过当前目标
ros2 topic pub /vibecoding/patrol/command std_msgs/String "data: skip"

# 停止巡检
ros2 topic pub /vibecoding/patrol/command std_msgs/String "data: stop"

# 清空所有目标
ros2 topic pub /vibecoding/patrol/command std_msgs/String "data: clear"

# 启用云台自动控制
ros2 topic pub /vibecoding/patrol/gimbal_auto std_msgs/Bool "data: true"

# 监听航点
ros2 topic echo /vibecoding/patrol/waypoints

# 监听状态
ros2 topic echo /vibecoding/patrol/status
```

## RViz可视化

### 添加巡检目标
1. 在RViz中点击 "Panels → Tool Properties"
2. 选择 "2D Pose Estimate" 或自定义工具
3. 在地图上点击添加目标

### 区域选择
1. 使用Marker在RViz中画方框
2. 设置Marker.type = CUBE 或 SPHERE
3. 系统自动在区域内生成巡检点

### 显示目标标记
```bash
ros2 run rviz2 rviz2 -d /path/to/display.rviz
# 添加 MarkerArray 显示项，topic: /vibecoding/patrol/targets_marker
```

## 注意事项

- 巡检目标需要配合飞行控制节点使用
- 云台自动控制需要gimbal_controller节点运行
- 区域选择需要RViz支持Marker发布
- 航点使用map坐标系