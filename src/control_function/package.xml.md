# control_function 包配置文�?(package.xml)

## 文件说明

ROS2包的元数据配置文件，定义了包名、版本、依赖关系等信息。是ROS2构建系统识别和管理包的基础�?

## 配置内容

### 基本信息

| 字段 | �?| 说明 |
|------|-----|------|
| `<name>` | control_function | 包名�?|
| `<version>` | 1.0.0 | 版本�?|
| `<description>` | 无人机智能控制系�?- 安全起飞、稳定悬停、可控巡检、安全返�?| 包描�?|

### 构建工具依赖

```xml
<buildtool_depend>ament_python</buildtool_depend>
```

使用 `ament_python` 构建系统，支持Python包�?

### ROS2运行时依�?

```xml
<depend>rclpy</depend>           # ROS2 Python客户端库
<depend>std_msgs</depend>        # 标准消息类型
<depend>geometry_msgs</depend>   # 几何消息类型
<depend>nav_msgs</depend>        # 导航消息类型
<depend>sensor_msgs</depend>     # 传感器消息类�?
<depend>mavros_msgs</depend>    # MAVROS消息类型（飞控通信�?
<depend>px4_msgs</depend>        # PX4消息类型
<depend>message_filters</depend> # 消息过滤器（时间同步�?
<depend>vision_msgs</depend>     # 视觉消息类型
<depend>visualization_msgs</depend> # 可视化消息类�?
```

## 节点可执行文�?

通过setup.py配置，以下节点可通过 `ros2 run` 启动�?

| 可执行文件名 | 入口模块 | 说明 |
|------------|---------|------|
| `health_check_node` | health_check_node:main | 健康检查节�?|
| `sensor_sync_node` | sensor_sync_node:main | 传感器融合节�?|
| `flight_control_node` | flight_control_node:main | 飞行控制节点 |
| `gimbal_controller_node` | gimbal_controller_node:main | 云台控制节点 |
| `lights_control_node` | lights_control_node:main | 灯光控制节点 |
| `semi_autonomous_patrol_node` | semi_autonomous_patrol_node:main | 半自动巡检节点 |

## 使用方法

### 构建�?

```bash
cd ~/fastlio_ws
colcon build --packages-select control_function
source install/setup.bash
```

### 运行节点

```bash
# 运行健康检查节�?
ros2 run control_function health_check_node

# 运行飞行控制节点
ros2 run control_function flight_control_node
```

## 依赖关系�?

```
control_function (package.xml)
    �?
    ├── rclpy (ROS2核心)
    ├── std_msgs (标准消息)
    ├── geometry_msgs (几何消息)
    ├── nav_msgs (导航消息)
    ├── sensor_msgs (传感器消�?
    �?
    ├── mavros_msgs (飞控通信)
    �?      └── 需�?mavros �?
    �?
    ├── px4_msgs (PX4飞控)
    �?      └── 需�?px4_msgs �?
    �?
    ├── message_filters (时间同步)
    �?
    ├── vision_msgs (视觉)
    └── visualization_msgs (可视�?
```

## 注意事项

- 所�?`<depend>` 标签会在构建时自动安装依�?
- 如果构建失败，检查是否缺少上述依赖包
- 可通过 `rosdep install` 安装系统依赖

