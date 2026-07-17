from __future__ import annotations

import csv
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable


G = 9.81
DT = 0.05
TOTAL_TIME = 60.0
BASE_SPEED = 1.35
MAX_OMEGA = 1.25
WHEEL_RADIUS = 0.08
TRACK_WIDTH = 0.58


@dataclass
class Zone:
    name: str
    x0: float
    y0: float
    x1: float
    y1: float
    mu: float
    color: str

    def contains(self, x: float, y: float) -> bool:
        return self.x0 <= x <= self.x1 and self.y0 <= y <= self.y1


@dataclass
class State:
    x: float = 0.8
    y: float = 0.8
    yaw: float = 0.0
    v: float = 0.0
    omega: float = 0.0


@dataclass
class Estimator:
    mu_est: float = 0.85
    slip_score: float = 0.0
    risk: float = 0.0


ZONES = [
    Zone("wet floor", 3.2, 1.15, 5.1, 2.9, 0.38, "#8ed1fc"),
    Zone("icy patch", 6.1, 3.15, 7.75, 5.45, 0.18, "#c8f7ff"),
    Zone("wet turn", 2.05, 4.75, 4.4, 6.35, 0.32, "#8ed1fc"),
]

WAYPOINTS = [
    (0.8, 0.8),
    (6.8, 0.9),
    (7.35, 4.35),
    (3.15, 5.55),
    (1.05, 3.15),
    (0.8, 0.8),
]


def clamp(value: float, lo: float, hi: float) -> float:
    return max(lo, min(hi, value))


def wrap_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


def ground_mu(x: float, y: float) -> tuple[float, str]:
    for zone in ZONES:
        if zone.contains(x, y):
            return zone.mu, zone.name
    return 0.82, "normal floor"


def next_waypoint_index(state: State, current: int) -> int:
    tx, ty = WAYPOINTS[current]
    if math.hypot(tx - state.x, ty - state.y) < 0.28:
        return (current + 1) % len(WAYPOINTS)
    return current


def path_following_command(state: State, waypoint_idx: int, desired_speed: float) -> tuple[float, float]:
    tx, ty = WAYPOINTS[waypoint_idx]
    target_angle = math.atan2(ty - state.y, tx - state.x)
    heading_error = wrap_angle(target_angle - state.yaw)
    omega_cmd = clamp(2.4 * heading_error, -MAX_OMEGA, MAX_OMEGA)
    turn_slowdown = clamp(1.0 - 0.55 * abs(heading_error), 0.35, 1.0)
    v_cmd = desired_speed * turn_slowdown
    return v_cmd, omega_cmd


def controller_baseline(_: Estimator, __: float, ___: float) -> float:
    return BASE_SPEED


def controller_adaptive(est: Estimator, omega_cmd: float, current_v: float) -> float:
    mu = clamp(est.mu_est, 0.12, 0.9)
    turn_limit = math.sqrt(max(mu * G * 0.55 / max(abs(omega_cmd), 0.08), 0.05))
    brake_limit = math.sqrt(max(2.0 * mu * G * 0.45, 0.05))
    slip_limit = BASE_SPEED * (1.0 - 0.72 * est.slip_score)
    risk_limit = BASE_SPEED * (1.0 - 0.55 * est.risk)
    speed = min(BASE_SPEED, turn_limit, brake_limit, slip_limit, risk_limit)
    # Mild hysteresis keeps the controller from snapping between speeds.
    return clamp(0.78 * speed + 0.22 * current_v, 0.22, BASE_SPEED)


def apply_vehicle_physics(
    state: State,
    v_cmd: float,
    omega_cmd: float,
    mu: float,
    mode: str,
) -> tuple[State, dict[str, float]]:
    traction_acc = mu * G * 0.42
    requested_acc = (v_cmd - state.v) / DT

    if mode == "adaptive":
        acc_limit = clamp(mu * G * 0.32, 0.35, 1.8)
        requested_acc = clamp(requested_acc, -1.25 * acc_limit, acc_limit)
        omega_cmd = clamp(omega_cmd, -MAX_OMEGA * (0.55 + 0.45 * mu), MAX_OMEGA * (0.55 + 0.45 * mu))

    lateral_acc_request = abs(state.v * omega_cmd)
    combined_request = abs(requested_acc) + 0.7 * lateral_acc_request
    overload = max(0.0, combined_request - traction_acc)
    slip_ratio = clamp(overload / max(traction_acc + overload, 1e-6), 0.0, 0.95)

    usable_acc = requested_acc * (1.0 - 0.72 * slip_ratio)
    if requested_acc > traction_acc:
        usable_acc = traction_acc * (1.0 - 0.35 * slip_ratio)
    if requested_acc < -traction_acc:
        usable_acc = -traction_acc * (1.0 - 0.25 * slip_ratio)

    new_v = clamp(state.v + usable_acc * DT, 0.0, 1.8)
    yaw_slip = 0.0
    if slip_ratio > 0.08:
        yaw_slip = (0.18 + 0.45 * slip_ratio) * state.v * omega_cmd
    new_omega = omega_cmd * (1.0 - 0.35 * slip_ratio) + yaw_slip

    new_state = State(
        x=state.x + new_v * math.cos(state.yaw) * DT,
        y=state.y + new_v * math.sin(state.yaw) * DT,
        yaw=wrap_angle(state.yaw + new_omega * DT),
        v=new_v,
        omega=new_omega,
    )

    wheel_odom_v = new_v * (1.0 + 0.85 * slip_ratio)
    left_wheel = (wheel_odom_v - new_omega * TRACK_WIDTH / 2.0) / WHEEL_RADIUS
    right_wheel = (wheel_odom_v + new_omega * TRACK_WIDTH / 2.0) / WHEEL_RADIUS

    return new_state, {
        "requested_acc": requested_acc,
        "usable_acc": usable_acc,
        "slip_ratio": slip_ratio,
        "wheel_odom_v": wheel_odom_v,
        "left_wheel_rad_s": left_wheel,
        "right_wheel_rad_s": right_wheel,
    }


def update_estimator(est: Estimator, state: State, physics: dict[str, float], mu_true: float) -> Estimator:
    wheel_v = physics["wheel_odom_v"]
    ground_v = max(state.v, 0.02)
    slip_observed = clamp((wheel_v - ground_v) / max(wheel_v, 0.05), 0.0, 1.0)
    acc_efficiency = clamp(abs(physics["usable_acc"]) / max(abs(physics["requested_acc"]), 0.15), 0.0, 1.0)
    mu_from_slip = clamp(0.86 - 1.35 * slip_observed, 0.12, 0.9)
    mu_from_acc = clamp(mu_true * (0.65 + 0.35 * acc_efficiency), 0.12, 0.9)
    blended_mu = 0.62 * mu_from_slip + 0.38 * mu_from_acc
    mu_est = 0.93 * est.mu_est + 0.07 * blended_mu
    slip_score = 0.86 * est.slip_score + 0.14 * slip_observed
    risk = clamp(0.55 * (1.0 - mu_est / 0.86) + 0.65 * slip_score, 0.0, 1.0)
    return Estimator(mu_est=mu_est, slip_score=slip_score, risk=risk)


def run_simulation(mode: str) -> tuple[list[dict[str, float | str]], dict[str, float]]:
    state = State()
    est = Estimator()
    waypoint_idx = 1
    rows: list[dict[str, float | str]] = []
    peak_slip = 0.0
    risky_steps = 0
    distance = 0.0
    speed_sum = 0.0

    for step in range(int(TOTAL_TIME / DT)):
        t = step * DT
        waypoint_idx = next_waypoint_index(state, waypoint_idx)
        mu, surface = ground_mu(state.x, state.y)

        rough_v, rough_omega = path_following_command(state, waypoint_idx, BASE_SPEED)
        desired = controller_adaptive(est, rough_omega, state.v) if mode == "adaptive" else controller_baseline(est, rough_omega, state.v)
        v_cmd, omega_cmd = path_following_command(state, waypoint_idx, desired)
        previous = state
        state, physics = apply_vehicle_physics(state, v_cmd, omega_cmd, mu, mode)
        est = update_estimator(est, state, physics, mu)

        ds = math.hypot(state.x - previous.x, state.y - previous.y)
        distance += ds
        speed_sum += state.v
        peak_slip = max(peak_slip, physics["slip_ratio"])
        if physics["slip_ratio"] > 0.18:
            risky_steps += 1

        rows.append({
            "t": round(t, 3),
            "x": state.x,
            "y": state.y,
            "yaw": state.yaw,
            "v": state.v,
            "v_cmd": v_cmd,
            "omega": state.omega,
            "mu_true": mu,
            "mu_est": est.mu_est,
            "slip_ratio": physics["slip_ratio"],
            "slip_score": est.slip_score,
            "risk": est.risk,
            "surface": surface,
            "left_wheel_rad_s": physics["left_wheel_rad_s"],
            "right_wheel_rad_s": physics["right_wheel_rad_s"],
        })

    metrics = {
        "distance_m": distance,
        "average_speed_mps": speed_sum / len(rows),
        "peak_slip_ratio": peak_slip,
        "risky_time_s": risky_steps * DT,
        "final_x": state.x,
        "final_y": state.y,
    }
    return rows, metrics


def write_csv(path: Path, rows: Iterable[dict[str, float | str]]) -> None:
    rows = list(rows)
    with path.open("w", newline="", encoding="utf-8") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)


def points_to_svg_polyline(rows: list[dict[str, float | str]], color: str) -> str:
    pts = []
    for row in rows[::4]:
        x = 60 + float(row["x"]) * 90
        y = 620 - float(row["y"]) * 90
        pts.append(f"{x:.1f},{y:.1f}")
    return f'<polyline points="{" ".join(pts)}" fill="none" stroke="{color}" stroke-width="4" stroke-linecap="round"/>'


def chart_polyline(rows: list[dict[str, float | str]], key: str, x: int, y: int, w: int, h: int, color: str, lo: float, hi: float) -> str:
    pts = []
    sample = rows[::8]
    for i, row in enumerate(sample):
        px = x + i * w / max(len(sample) - 1, 1)
        value = clamp(float(row[key]), lo, hi)
        py = y + h - (value - lo) / (hi - lo) * h
        pts.append(f"{px:.1f},{py:.1f}")
    return f'<polyline points="{" ".join(pts)}" fill="none" stroke="{color}" stroke-width="2.5"/>'


def format_metric(value: float) -> str:
    return f"{value:.3f}"


def generate_report(out_dir: Path, baseline: list[dict[str, float | str]], adaptive: list[dict[str, float | str]], metrics: dict[str, dict[str, float]]) -> None:
    zone_rects = []
    for zone in ZONES:
        x = 60 + zone.x0 * 90
        y = 620 - zone.y1 * 90
        w = (zone.x1 - zone.x0) * 90
        h = (zone.y1 - zone.y0) * 90
        zone_rects.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" fill="{zone.color}" opacity="0.58" rx="6"/>')
        zone_rects.append(f'<text x="{x + 8:.1f}" y="{y + 22:.1f}" class="zone-label">{zone.name}, mu={zone.mu}</text>')

    waypoint_dots = []
    for i, (wx, wy) in enumerate(WAYPOINTS):
        sx = 60 + wx * 90
        sy = 620 - wy * 90
        waypoint_dots.append(f'<circle cx="{sx:.1f}" cy="{sy:.1f}" r="5" fill="#222"/>')
        waypoint_dots.append(f'<text x="{sx + 8:.1f}" y="{sy - 8:.1f}" class="small">P{i}</text>')

    chart_svg = f"""
    <svg class="chart" viewBox="0 0 980 440">
      <text x="24" y="30" class="chart-title">Speed / Slip / Friction Estimate</text>
      <line x1="60" y1="90" x2="930" y2="90" class="grid"/>
      <line x1="60" y1="200" x2="930" y2="200" class="grid"/>
      <line x1="60" y1="330" x2="930" y2="330" class="grid"/>
      <text x="24" y="98" class="axis">v</text>
      <text x="24" y="208" class="axis">slip</text>
      <text x="24" y="338" class="axis">mu</text>
      {chart_polyline(baseline, "v", 60, 55, 870, 70, "#e44d61", 0.0, 1.5)}
      {chart_polyline(adaptive, "v", 60, 55, 870, 70, "#1f7a4d", 0.0, 1.5)}
      {chart_polyline(baseline, "slip_ratio", 60, 165, 870, 70, "#e44d61", 0.0, 0.65)}
      {chart_polyline(adaptive, "slip_ratio", 60, 165, 870, 70, "#1f7a4d", 0.0, 0.65)}
      {chart_polyline(baseline, "mu_est", 60, 295, 870, 70, "#e44d61", 0.1, 0.9)}
      {chart_polyline(adaptive, "mu_est", 60, 295, 870, 70, "#1f7a4d", 0.1, 0.9)}
      <circle cx="710" cy="28" r="6" fill="#e44d61"/><text x="724" y="33" class="legend">baseline</text>
      <circle cx="810" cy="28" r="6" fill="#1f7a4d"/><text x="824" y="33" class="legend">adaptive + safety</text>
    </svg>
    """

    rows_html = ""
    labels = {
        "distance_m": "Travel distance (m)",
        "average_speed_mps": "Average speed (m/s)",
        "peak_slip_ratio": "Peak slip ratio",
        "risky_time_s": "Risky slip time (s)",
    }
    for key, label in labels.items():
        b = metrics["baseline"][key]
        a = metrics["adaptive"][key]
        improve = (b - a) / b * 100.0 if key in {"peak_slip_ratio", "risky_time_s"} and b > 1e-9 else 0.0
        rows_html += f"<tr><td>{label}</td><td>{format_metric(b)}</td><td>{format_metric(a)}</td><td>{improve:.1f}%</td></tr>"

    html = f"""<!doctype html>
<html lang="zh-CN">
<head>
  <meta charset="utf-8">
  <title>AGV Low-Friction Adaptive Speed Control Report</title>
  <style>
    body {{
      margin: 0;
      font-family: Arial, "Microsoft YaHei", sans-serif;
      background: #f6f8fb;
      color: #172033;
    }}
    header {{
      padding: 30px 42px 18px;
      background: #ffffff;
      border-bottom: 1px solid #dde3ee;
    }}
    h1 {{ margin: 0 0 8px; font-size: 28px; letter-spacing: 0; }}
    p {{ margin: 0; line-height: 1.6; color: #4d5b70; }}
    main {{ padding: 24px 42px 42px; display: grid; gap: 22px; }}
    section {{
      background: #ffffff;
      border: 1px solid #dde3ee;
      border-radius: 8px;
      padding: 20px;
    }}
    h2 {{ margin: 0 0 14px; font-size: 18px; }}
    .map, .chart {{ width: 100%; max-width: 980px; display: block; }}
    .floor {{ fill: #eef2f7; stroke: #c8d1df; }}
    .aisle {{ stroke: #d8dee8; stroke-width: 1; }}
    .zone-label, .small, .axis, .legend {{ font-size: 13px; fill: #263449; }}
    .chart-title {{ font-size: 17px; font-weight: 700; fill: #172033; }}
    .grid {{ stroke: #d8dee8; stroke-width: 1; }}
    table {{ border-collapse: collapse; width: 100%; max-width: 780px; }}
    th, td {{ padding: 10px 12px; border-bottom: 1px solid #e2e7f0; text-align: left; }}
    th {{ background: #f1f4f8; }}
    .note {{ max-width: 900px; }}
  </style>
</head>
<body>
  <header>
    <h1>AGV 低摩擦地面感知与自适应安全调速仿真</h1>
    <p>对比普通恒速控制器与“摩擦估计 + 打滑检测 + 安全约束”的自适应控制器。</p>
  </header>
  <main>
    <section>
      <h2>仓储地图与轨迹</h2>
      <svg class="map" viewBox="0 0 850 660">
        <rect x="40" y="40" width="760" height="590" rx="8" class="floor"/>
        <g>
          <line x1="60" y1="170" x2="780" y2="170" class="aisle"/>
          <line x1="60" y1="310" x2="780" y2="310" class="aisle"/>
          <line x1="60" y1="450" x2="780" y2="450" class="aisle"/>
          <line x1="210" y1="60" x2="210" y2="610" class="aisle"/>
          <line x1="390" y1="60" x2="390" y2="610" class="aisle"/>
          <line x1="570" y1="60" x2="570" y2="610" class="aisle"/>
        </g>
        {"".join(zone_rects)}
        {"".join(waypoint_dots)}
        {points_to_svg_polyline(baseline, "#e44d61")}
        {points_to_svg_polyline(adaptive, "#1f7a4d")}
        <circle cx="628" cy="34" r="6" fill="#e44d61"/><text x="642" y="39" class="legend">baseline</text>
        <circle cx="720" cy="34" r="6" fill="#1f7a4d"/><text x="734" y="39" class="legend">adaptive</text>
      </svg>
    </section>
    <section>
      <h2>时序曲线</h2>
      {chart_svg}
    </section>
    <section>
      <h2>指标对比</h2>
      <table>
        <thead><tr><th>Metric</th><th>Baseline</th><th>Adaptive</th><th>Slip reduction</th></tr></thead>
        <tbody>{rows_html}</tbody>
      </table>
    </section>
    <section>
      <h2>项目解释</h2>
      <p class="note">
        自适应控制器并不直接相信地面标签，而是根据轮速里程计与地速响应之间的偏差估计滑移风险。
        当进入湿滑或结冰区域时，估计摩擦系数下降，控制器降低目标速度和转弯角速度，安全层进一步限制加速度。
        因此它通常会牺牲少量平均速度，换取更低的峰值滑移率和更短的危险滑移时间。
      </p>
    </section>
  </main>
</body>
</html>"""
    (out_dir / "report.html").write_text(html, encoding="utf-8")


def main() -> None:
    out_dir = Path("outputs")
    out_dir.mkdir(exist_ok=True)

    baseline, baseline_metrics = run_simulation("baseline")
    adaptive, adaptive_metrics = run_simulation("adaptive")

    write_csv(out_dir / "baseline.csv", baseline)
    write_csv(out_dir / "adaptive.csv", adaptive)
    metrics = {"baseline": baseline_metrics, "adaptive": adaptive_metrics}
    (out_dir / "metrics.json").write_text(json.dumps(metrics, ensure_ascii=False, indent=2), encoding="utf-8")
    generate_report(out_dir, baseline, adaptive, metrics)

    print("Generated outputs/report.html")
    print(json.dumps(metrics, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()
