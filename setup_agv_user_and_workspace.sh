#!/usr/bin/env bash
set -euo pipefail

if [[ "$(id -u)" -ne 0 ]]; then
  echo "Please run as root."
  exit 1
fi

if ! id agv >/dev/null 2>&1; then
  adduser --disabled-password --gecos "" agv
fi

usermod -aG sudo agv
cat >/etc/sudoers.d/agv-nopasswd <<'EOF'
agv ALL=(ALL) NOPASSWD:ALL
EOF
chmod 0440 /etc/sudoers.d/agv-nopasswd

cat >/etc/wsl.conf <<'EOF'
[user]
default=agv
EOF

AGV_HOME="/home/agv"
WORKSPACE="${AGV_HOME}/agv_ws"
mkdir -p "${WORKSPACE}/src"
chown -R agv:agv "${AGV_HOME}"

if ! grep -q "/opt/ros/humble/setup.bash" "${AGV_HOME}/.bashrc"; then
  echo "source /opt/ros/humble/setup.bash" >> "${AGV_HOME}/.bashrc"
fi

sudo -u agv bash -lc "source /opt/ros/humble/setup.bash && cd '${WORKSPACE}/src' && test -d agv_low_friction || ros2 pkg create agv_low_friction --build-type ament_python --dependencies rclpy geometry_msgs nav_msgs sensor_msgs std_msgs"

PACKAGE_DIR="${WORKSPACE}/src/agv_low_friction"
mkdir -p "${PACKAGE_DIR}/agv_low_friction" "${PACKAGE_DIR}/launch" "${PACKAGE_DIR}/worlds"

cat >"${PACKAGE_DIR}/agv_low_friction/agv_state_publisher.py" <<'PY'
import math

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from std_msgs.msg import Float32


class AgvStatePublisher(Node):
    def __init__(self):
        super().__init__("agv_state_publisher")
        self.cmd_sub = self.create_subscription(Twist, "cmd_vel", self.on_cmd_vel, 10)
        self.odom_pub = self.create_publisher(Odometry, "odom", 10)
        self.slip_pub = self.create_publisher(Float32, "slip_ratio", 10)
        self.mu_pub = self.create_publisher(Float32, "mu_estimate", 10)
        self.timer = self.create_timer(0.05, self.on_timer)

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.v = 0.0
        self.omega = 0.0
        self.cmd_v = 0.0
        self.cmd_omega = 0.0
        self.mu_estimate = 0.82
        self.last_time = self.get_clock().now()

    def on_cmd_vel(self, msg):
        self.cmd_v = max(-1.5, min(1.5, msg.linear.x))
        self.cmd_omega = max(-1.2, min(1.2, msg.angular.z))

    def surface_mu(self):
        if 2.5 <= self.x <= 4.5 and -1.0 <= self.y <= 1.0:
            return 0.35
        if 5.5 <= self.x <= 7.0 and 1.0 <= self.y <= 3.0:
            return 0.18
        return 0.82

    def on_timer(self):
        now = self.get_clock().now()
        dt = max((now - self.last_time).nanoseconds / 1e9, 1e-3)
        self.last_time = now

        mu = self.surface_mu()
        traction_acc = mu * 9.81 * 0.35
        requested_acc = (self.cmd_v - self.v) / dt
        overload = max(0.0, abs(requested_acc) + 0.7 * abs(self.v * self.cmd_omega) - traction_acc)
        slip_ratio = min(0.95, overload / max(traction_acc + overload, 1e-6))

        usable_acc = max(-traction_acc, min(traction_acc, requested_acc)) * (1.0 - 0.55 * slip_ratio)
        self.v += usable_acc * dt
        self.omega = self.cmd_omega * (1.0 - 0.3 * slip_ratio)
        self.x += self.v * math.cos(self.yaw) * dt
        self.y += self.v * math.sin(self.yaw) * dt
        self.yaw += self.omega * dt

        self.mu_estimate = 0.94 * self.mu_estimate + 0.06 * max(0.12, min(0.9, 0.86 - 1.2 * slip_ratio))

        odom = Odometry()
        odom.header.stamp = now.to_msg()
        odom.header.frame_id = "odom"
        odom.child_frame_id = "base_link"
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw / 2.0)
        odom.pose.pose.orientation.w = math.cos(self.yaw / 2.0)
        odom.twist.twist.linear.x = self.v
        odom.twist.twist.angular.z = self.omega
        self.odom_pub.publish(odom)

        slip_msg = Float32()
        slip_msg.data = float(slip_ratio)
        self.slip_pub.publish(slip_msg)

        mu_msg = Float32()
        mu_msg.data = float(self.mu_estimate)
        self.mu_pub.publish(mu_msg)


def main():
    rclpy.init()
    node = AgvStatePublisher()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == "__main__":
    main()
PY

cat >"${PACKAGE_DIR}/launch/agv_demo.launch.py" <<'PY'
from launch import LaunchDescription
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        Node(
            package="agv_low_friction",
            executable="agv_state_publisher",
            name="agv_state_publisher",
            output="screen",
        )
    ])
PY

cat >"${PACKAGE_DIR}/worlds/warehouse_low_friction.sdf" <<'SDF'
<?xml version="1.0" ?>
<sdf version="1.7">
  <world name="warehouse_low_friction">
    <scene>
      <ambient>0.6 0.6 0.6 1</ambient>
      <background>0.85 0.88 0.92 1</background>
    </scene>
    <light name="sun" type="directional">
      <pose>0 0 10 0 0 0</pose>
      <diffuse>0.8 0.8 0.8 1</diffuse>
      <direction>-0.5 0.1 -0.9</direction>
    </light>
    <model name="warehouse_floor">
      <static>true</static>
      <link name="floor_link">
        <collision name="collision">
          <geometry>
            <box><size>10 7 0.05</size></box>
          </geometry>
        </collision>
        <visual name="visual">
          <geometry>
            <box><size>10 7 0.05</size></box>
          </geometry>
          <material>
            <ambient>0.72 0.74 0.76 1</ambient>
            <diffuse>0.72 0.74 0.76 1</diffuse>
          </material>
        </visual>
      </link>
    </model>
    <model name="wet_zone">
      <static>true</static>
      <pose>3.5 0 0.035 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><box><size>2.0 2.0 0.02</size></box></geometry>
          <material>
            <ambient>0.2 0.55 1.0 0.75</ambient>
            <diffuse>0.2 0.55 1.0 0.75</diffuse>
          </material>
        </visual>
      </link>
    </model>
    <model name="icy_zone">
      <static>true</static>
      <pose>6.25 2.0 0.04 0 0 0</pose>
      <link name="link">
        <visual name="visual">
          <geometry><box><size>1.5 2.0 0.02</size></box></geometry>
          <material>
            <ambient>0.75 0.95 1.0 0.85</ambient>
            <diffuse>0.75 0.95 1.0 0.85</diffuse>
          </material>
        </visual>
      </link>
    </model>
  </world>
</sdf>
SDF

python3 - <<PY
from pathlib import Path
path = Path("${PACKAGE_DIR}/setup.py")
text = path.read_text()
text = text.replace(
    "from setuptools import setup",
    "from setuptools import setup\nfrom glob import glob\nimport os",
)
text = text.replace(
    "('share/' + package_name, ['package.xml']),",
    "('share/' + package_name, ['package.xml']),\n        (os.path.join('share', package_name, 'launch'), glob('launch/*.launch.py')),\n        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.sdf')),",
)
text = text.replace(
    "entry_points={\n        'console_scripts': [\n        ],\n    },",
    "entry_points={\n        'console_scripts': [\n            'agv_state_publisher = agv_low_friction.agv_state_publisher:main',\n        ],\n    },",
)
path.write_text(text)
PY

chown -R agv:agv "${WORKSPACE}"
sudo -u agv bash -lc "source /opt/ros/humble/setup.bash && cd '${WORKSPACE}' && colcon build"

echo "AGV user and ROS workspace are ready."
