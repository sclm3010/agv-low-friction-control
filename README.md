# AGV Low-Friction Adaptive Safety Control

> A dependency-free warehouse AGV simulation for online slip detection,
> friction-risk estimation, and adaptive speed limiting.

[![Python 3.10+](https://img.shields.io/badge/Python-3.10%2B-2F6BDE?logo=python&logoColor=white)](https://www.python.org/)
![Simulation](https://img.shields.io/badge/simulation-deterministic-174EA6)
![ROS 2](https://img.shields.io/badge/ROS%202-Humble-E58A2B?logo=ros&logoColor=white)

The prototype models a warehouse route containing normal, wet, and icy floor
regions. It compares a baseline path-following controller with an adaptive
safety controller that reduces speed when estimated friction, slip, or turning
risk becomes unsafe.

中文简介：面向仓储 AGV 的低摩擦地面感知与自适应安全调速仿真，包含可复现
数据、可视化报告，以及向 ROS 2 / Gazebo 迁移的环境脚本。

![AGV low-friction simulation results](assets/agv-safety-demo.png)

## Results

The adaptive controller trades a modest reduction in average speed for a clear
improvement in the two safety indicators used by this prototype.

| Metric | Baseline | Adaptive | Change |
|---|---:|---:|---:|
| Peak slip ratio | 0.950 | **0.468** | **-50.7%** |
| Risky slip time | 7.20 s | **5.05 s** | **-29.9%** |
| Average speed | 1.238 m/s | 1.146 m/s | -7.5% |

These values come directly from `outputs/metrics.json` after a deterministic
60-second simulation.

## Control pipeline

```text
Wheel odometry + ground-speed estimate
                  |
                  v
        Slip and friction estimator
                  |
                  v
   Adaptive speed / turn / braking limits
                  |
                  v
             Safety shield
                  |
                  v
              AGV dynamics
```

The safety layer constrains acceleration, braking, speed, and turn rate before
the slip and risk metrics are computed.

## Quick start

The core simulation uses only the Python standard library.

```powershell
git clone https://github.com/sclm3010/agv-low-friction-control.git
cd agv-low-friction-control
python agv_low_friction_sim.py
```

The command regenerates:

- `outputs/report.html`: interactive visual report.
- `outputs/baseline.csv`: baseline controller time series.
- `outputs/adaptive.csv`: adaptive controller time series.
- `outputs/metrics.json`: quantitative comparison.

Open `outputs/report.html` in a browser to inspect the route, speed, slip ratio,
friction estimate, and risk level.

To rebuild the README figure:

```powershell
python -m pip install matplotlib
python scripts/generate_demo.py
```

## Scenario

- Shelf-to-person warehouse transport route.
- Normal floor, wet-floor zones, and an icy patch.
- Wheel-speed odometry plus IMU/ground-speed-style slip observation.
- Online friction-risk estimation.
- Adaptive speed control and safety constraints.

## Repository structure

```text
agv-low-friction-control/
  agv_low_friction_sim.py       # Simulation, controllers, report generator
  outputs/                      # Checked-in reproducible results
  docs/project_proposal.md      # Chinese project proposal
  docs/paper_outline.md         # Paper outline
  scripts/generate_demo.py      # README figure generator
  ROS_GAZEBO_SETUP.md           # ROS 2 / Gazebo setup guide
  *.sh / *.ps1                  # WSL2 and simulation environment helpers
```

## ROS 2 / Gazebo path

The repository includes installation and verification helpers for WSL2, ROS 2
Humble, and Gazebo. Start with [ROS_GAZEBO_SETUP.md](ROS_GAZEBO_SETUP.md).
These scripts support migration of the 2D prototype into a robotics simulation
environment; they are not a complete ROS navigation stack.

## Limitations

- This is a deterministic 2D prototype, not a validated physical vehicle model.
- The friction estimator uses simulated signals and simplified dynamics.
- The adaptive controller is rule-based; no reinforcement-learning policy is
  claimed in the current version.
- Real deployment would require sensor calibration, hardware tests, and a
  formally reviewed safety layer.

## Project documents

- [Project proposal](docs/project_proposal.md)
- [Paper outline](docs/paper_outline.md)
- [ROS 2 / Gazebo setup](ROS_GAZEBO_SETUP.md)
