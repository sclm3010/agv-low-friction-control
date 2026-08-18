# Adaptive Slip Suppression for Differential-Drive AGVs on Low-Friction Surfaces

> A simulation-based study of startup false activation, low-friction command-motion mismatch, and the safety-efficiency trade-off in adaptive AGV speed control.

This project began as a dependency-free two-dimensional prototype and later developed into a ROS 2 / Gazebo research workspace using TurtleBot3 Burger, Nav2, and Python. This public repository contains the early prototype and migration material. The later ROS 2 controller package, formal-experiment raw data, and full analysis workspace are **not yet public**.

## Research Question

How can a differential-drive AGV reduce high command-motion mismatch on a low-friction surface without imposing unnecessary speed reduction during normal startup?

The study treats this as a controller-selection problem with competing objectives:

- suppress upper-tail mismatch under low friction;
- avoid false intervention caused by normal acceleration lag;
- preserve task-completion efficiency; and
- keep the control logic interpretable and reproducible.

## Why Startup False Activation Matters

At a command edge, wheel or odometry velocity can respond before the simulated vehicle reaches the requested motion. A detector can mistake this ordinary acceleration transient for persistent low-friction behavior and reduce speed even on normal ground.

In the formal protocol, `adaptive_v2` activated in all five normal-ground trials, with mean `alpha = 0.923` and mean activation time `14.08 s`. The acceleration-aware `adaptive_v3` remained at `alpha = 1.0` in all five trials and produced no false activation. The result supports improved startup selectivity under the tested protocol; it is not evidence of universal physical slip detection.

## Control Strategies

| Research name | Source/configuration name | Role |
|---|---|---|
| Baseline | `baseline` | Passes the velocity command without compensation. |
| Fixed | `fixed` | Applies a fixed speed multiplier after detector activation. |
| Base Adaptive | `adaptive_v2` | Adjusts the multiplier using mismatch level and trend. |
| Acceleration-Aware Adaptive | `adaptive_v3` | Adds acceleration-aware correction and a startup observation interval to the v2 control logic. |

The manuscript-facing names **Base Adaptive** and **Acceleration-Aware Adaptive** map directly to `adaptive_v2` and `adaptive_v3`; the configuration names are retained here to avoid a mismatch between documentation and the later workspace.

## Experimental Design

The later research workspace uses ROS 2 Humble, Gazebo, TurtleBot3 Burger, Nav2, and Python. The frozen primary experiment is a randomized-block design:

```text
2 surfaces × 4 controllers × 5 repeated trials = 40 formal experiments
```

- Surfaces: normal ground and a reference ice patch with Gazebo ODE friction parameters `mu = mu2 = 0.05`.
- Controllers: Baseline, Fixed, Base Adaptive, and Acceleration-Aware Adaptive.
- Primary outcome: P95 executed command-motion mismatch during commanded motion.
- Additional outcomes: mean mismatch, controller multiplier `alpha`, activation duration, task time, recovery behavior, and phase-based mismatch.
- Completion: all 40 trials passed the post-run quality gates.

These formal experiments belong to the later local workspace and cannot be rerun from the code currently published in this repository.

## Key Results

### Normal-ground startup behavior

| Controller | Trials without false activation | Mean alpha | Mean activation time |
|---|---:|---:|---:|
| Base Adaptive (`adaptive_v2`) | 0/5 | 0.923 | 14.08 s |
| Acceleration-Aware Adaptive (`adaptive_v3`) | **5/5** | **1.000** | **0.00 s** |

### Reference ice surface, relative to Baseline

| Controller | P95 executed mismatch | Task time |
|---|---:|---:|
| Base Adaptive (`adaptive_v2`) | **75.2% lower** | 5.4% higher |
| Acceleration-Aware Adaptive (`adaptive_v3`) | **53.1% lower** | 0.9% higher |

Fixed compensation was not effective in this setup: relative to Baseline, mean executed mismatch increased by approximately `22.6%`, P95 mismatch increased by approximately `30.3%`, and task time increased by approximately `72.2%`.

Phase-based analysis showed that the main mismatch burden occurred during acceleration. On the ice condition, acceleration-stage mean mismatch was:

| Baseline | Base Adaptive | Acceleration-Aware Adaptive |
|---:|---:|---:|
| 0.3680 | **0.1241** | 0.2560 |

## Safety-Efficiency Trade-off

The results do not identify one universally superior controller. Base Adaptive produced the strongest tested P95 mismatch suppression, while Acceleration-Aware Adaptive removed observed normal-ground false activation and stayed closer to Baseline task time. The preferred controller therefore depends on whether the application prioritizes stronger low-friction intervention or startup selectivity and throughput.

A separate component ablation supports interpreting the v3 behavior as a combination of its startup observation interval and acceleration-aware correction. Those ablation trials form a separate dataset and are not pooled with the primary 40-trial comparison.

## Metric Design

The primary evaluation quantity is **executed command-motion mismatch**: a normalized difference between the compensated velocity command and Gazebo model-state velocity during commanded motion. It is a simulation-specific control-response proxy, not a direct measurement of physical tire-ground slip.

P95 is emphasized because isolated start/stop transients can dominate the maximum. Maximum values remain useful for diagnostics, but they are not the main basis for comparing sustained upper-tail exposure.

## Research Workflow

The later research workflow includes:

1. controller and detector validation before formal experiments;
2. 40 repeated primary trials across two surfaces and four controllers;
3. phase-based startup, acceleration, steady-motion, and stopping analysis;
4. a separate acceleration-aware controller ablation study;
5. supplementary friction screening at `mu = 0.10` and `mu = 0.20`;
6. descriptive statistics, uncertainty-aware comparisons, and paper figures; and
7. a manuscript draft in preparation.

The supplementary friction matrix contains 24 trials (`n = 3` per condition). It is treated as supportive robustness evidence rather than proof of broad generalization.

## Repository Structure

```text
agv-low-friction-control/
  agv_low_friction_sim.py       # Public deterministic 2D prototype
  outputs/                      # Prototype CSV, JSON, and HTML outputs
  assets/agv-safety-demo.png    # Early prototype visualization
  scripts/generate_demo.py      # Prototype figure generator
  docs/project_proposal.md      # Early project proposal
  docs/paper_outline.md         # Early paper outline
  ROS_GAZEBO_SETUP.md           # ROS 2 / Gazebo setup and migration notes
  *.sh / *.ps1                  # WSL2 and environment helpers
```

## What Is Public vs. Not Yet Public

**Public in this repository**

- the dependency-free two-dimensional prototype;
- deterministic prototype outputs and an HTML report;
- the early proposal, paper outline, and ROS/Gazebo setup notes; and
- environment and migration helper scripts.

**Not yet public**

- the complete ROS 2 / Gazebo controller package and launch workflow;
- the 40-trial formal-experiment raw CSV files;
- the separate ablation and robustness datasets;
- the complete statistical-analysis and paper-figure pipeline; and
- the current manuscript draft.

The research results summarized above describe the later workspace. They should not be interpreted as artifacts already reproduced by this public repository.

## Early Prototype Visualization

![Early prototype visualization of the AGV safety-control simulation](assets/agv-safety-demo.png)

The figure above belongs to the public deterministic 2D prototype, not the later Gazebo experiment. Its checked-in `outputs/metrics.json` reports:

| Prototype metric | Baseline | Adaptive | Change |
|---|---:|---:|---:|
| Peak prototype slip ratio | 0.950 | 0.468 | -50.7% |
| Risky prototype slip time | 7.20 s | 5.05 s | -29.9% |
| Average speed | 1.238 m/s | 1.146 m/s | -7.5% |

These prototype metrics use simplified two-dimensional dynamics and are separate from the later ROS 2 / Gazebo results.

## Quick Start for the Existing Prototype

The public simulation uses only the Python standard library:

```powershell
git clone https://github.com/sclm3010/agv-low-friction-control.git
cd agv-low-friction-control
python agv_low_friction_sim.py
```

The command regenerates:

- `outputs/report.html`;
- `outputs/baseline.csv`;
- `outputs/adaptive.csv`; and
- `outputs/metrics.json`.

To rebuild the prototype figure:

```powershell
python -m pip install matplotlib
python scripts/generate_demo.py
```

## Research Status

- Primary 40-trial Gazebo experiment: completed.
- Phase-based analysis and statistical analysis: completed.
- Acceleration-aware controller ablation: completed as a separate dataset.
- Supplementary friction robustness screening: completed.
- Paper figures and manuscript draft: completed and under continued revision.
- Public release of the later ROS 2 workspace and raw data: not yet completed.

## Limitations

- This is a **simulation-based study** with no real-AGV validation yet.
- Gazebo friction parameters approximate surface conditions and do not establish a calibrated real-world coefficient-to-surface mapping.
- Gazebo model-state velocity is an independent simulation reference, not a physical-vehicle measurement pipeline.
- The adaptive controllers are rule-based; no reinforcement-learning policy is claimed.
- The reported comparisons are specific to the tested route, robot model, friction settings, velocity profile, and controller parameters.
- Real deployment would require sensor calibration, state-estimation validation, hardware experiments, and a formally reviewed safety layer.

## Early Project Documents

- [Project proposal](docs/project_proposal.md)
- [Paper outline](docs/paper_outline.md)
- [ROS 2 / Gazebo setup notes](ROS_GAZEBO_SETUP.md)
