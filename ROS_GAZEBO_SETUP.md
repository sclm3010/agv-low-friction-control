# ROS 2 / Gazebo WSL2 Setup

当前电脑已经安装：

- WSL 2
- Ubuntu 22.04.5 LTS
- ROS 2 Humble
- Gazebo Fortress / Ignition Gazebo 6
- `ros-humble-ros-gz`
- `colcon`
- `rosdep`
- Python 3 / pip / venv
- C++ build tools

## 打开 Ubuntu

在 PowerShell 中运行：

```powershell
wsl -d Ubuntu-22.04
```

当前 Ubuntu 默认进入 `root` 用户。进入后 ROS 环境会自动加载：

```bash
ros2 --help
```

如果没有自动加载，可以手动运行：

```bash
source /opt/ros/humble/setup.bash
```

## 验证 ROS 2

```bash
source /opt/ros/humble/setup.bash
ros2 run demo_nodes_cpp talker
```

再开一个 Ubuntu 窗口：

```bash
source /opt/ros/humble/setup.bash
ros2 topic echo /chatter
```

能看到 `Hello World` 消息即表示 ROS 2 通信正常。

## 验证 Gazebo

```bash
ign gazebo --versions
```

当前版本应显示类似：

```text
6.18.0
```

启动 Gazebo GUI：

```bash
ign gazebo
```

如果 GUI 没有显示，通常是 WSLg 或显卡驱动问题，ROS/Gazebo 包本身已经安装成功。

## 项目目录

Windows 项目目录在：

```text
<project-directory>
```

Ubuntu 中对应路径是：

```bash
/mnt/c/Users/14814/Documents/Geeks
```

## 安装脚本

ROS/Gazebo 安装脚本保存在：

```text
install_ros_gazebo_ubuntu.sh
```

WSL 相关安装脚本保存在：

```text
install_wsl2.ps1
install_wsl_component.ps1
```

## 注意事项

- 当前 Ubuntu 默认用户已设置为 `agv`。
- `agv` 用户已加入 sudo 组，并配置为本机开发用的免密码 sudo。

## AGV ROS 2 工作区

已创建工作区：

```bash
/home/agv/agv_ws
```

已创建 ROS 2 package：

```bash
agv_low_friction
```

该 package 当前包含：

- `agv_state_publisher`：简化 AGV 状态节点。
- Gazebo 内置 AGV 差速小车模型：`agv`。
- Gazebo DiffDrive 控制插件。
- `/cmd_vel` 输入：速度指令。
- `/odom` 输出：AGV 里程计。
- `/slip_ratio` 输出：滑移率。
- `/mu_estimate` 输出：摩擦估计值。
- `warehouse_low_friction.sdf`：低摩擦仓储世界骨架。

启动 AGV 节点：

```bash
source /opt/ros/humble/setup.bash
source ~/agv_ws/install/setup.bash
ros2 launch agv_low_friction agv_demo.launch.py
```

另开一个 Ubuntu 窗口发送速度命令：

```bash
source /opt/ros/humble/setup.bash
source ~/agv_ws/install/setup.bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 1.0}, angular: {z: 0.2}}"
```

查看输出：

```bash
ros2 topic echo /odom
ros2 topic echo /slip_ratio
ros2 topic echo /mu_estimate
```

## 启动 Gazebo AGV

启动低摩擦仓储世界和 AGV 小车：

```bash
~/start_gazebo_low_friction.sh
```

另开一个 Ubuntu 窗口启动 ROS-Gazebo bridge：

```bash
source /opt/ros/humble/setup.bash
source ~/agv_ws/install/setup.bash
ros2 launch agv_low_friction agv_gazebo_bridge.launch.py
```

再开一个 Ubuntu 窗口发送 ROS 2 速度命令：

```bash
source /opt/ros/humble/setup.bash
source ~/agv_ws/install/setup.bash
ros2 topic pub --once /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.5}, angular: {z: 0.2}}"
```

查看 Gazebo 小车里程计：

```bash
ros2 topic echo /odom
```

如果小车不动，先确认 Gazebo 没有暂停。可以在 Gazebo 界面点击播放按钮，或运行：

```bash
ign service -s /world/warehouse_low_friction/control \
  --reqtype ignition.msgs.WorldControl \
  --reptype ignition.msgs.Boolean \
  --timeout 1000 \
  --req "pause: false"
```
