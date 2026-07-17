# AGV Low-Friction Adaptive Speed Control Demo

这个项目是一个面向仓储 AGV 的低摩擦地面感知与自适应调速仿真原型。

核心场景：

- AGV 执行货架到人搬运任务。
- 地图中存在正常地面、湿滑地面和结冰地面。
- 车辆通过轮速里程计、IMU/地速估计来检测 wheel slip。
- 系统在线估计地面摩擦风险，并据此自适应降低速度。
- 安全层限制加速度和转弯速度，防止控制策略给出危险动作。

## 当前版本产出

运行 `agv_low_friction_sim.py` 后会生成：

- `outputs/report.html`：可视化报告，包含地图、轨迹、速度、滑移率、摩擦估计、风险等级和指标对比。
- `outputs/baseline.csv`：普通控制器实验数据。
- `outputs/adaptive.csv`：自适应安全控制器实验数据。
- `outputs/metrics.json`：两种控制器的量化指标。

## 运行方式

如果电脑装了 Python：

```powershell
python agv_low_friction_sim.py
```

在当前 Codex 环境中，可以使用内置 Python：

项目只使用 Python 标准库，不需要额外安装依赖。

然后打开：

```text
outputs/report.html
```

## 可以写成的题目

《面向仓储 AGV 的低摩擦地面在线估计与自适应安全调速方法》

## 技术路线

1. 建立仓储 AGV 二维运动仿真环境。
2. 设置正常、湿滑、结冰三类地面摩擦区域。
3. 根据轮速里程计和 IMU/地速差异检测打滑。
4. 通过滑移率和加速度响应估计摩擦风险。
5. 设计基于摩擦估计的自适应速度控制器。
6. 增加 safety shield，对最大速度、加速度、制动和转弯速度进行约束。
7. 与普通恒速控制器进行对比实验。

## 后续升级方向

- 加入强化学习调速策略，用当前自适应控制器作为 baseline。
- 增加载重变化、货架质量、坡度、传感器噪声。
- 升级到 ROS/Gazebo 或 Isaac Sim。
- 把 `report.html` 中的图表扩展成答辩展示界面。

## ROS / Gazebo 实验环境

仓库同时保留了 WSL2、ROS 2 Humble 和 Gazebo 的安装与验证脚本。参见
[`ROS_GAZEBO_SETUP.md`](ROS_GAZEBO_SETUP.md)。这些脚本用于后续把二维原型迁移到
机器人仿真环境。
