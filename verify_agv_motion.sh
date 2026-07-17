#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/humble/setup.bash

echo "Command topic info:"
ign topic -i -t /model/agv/cmd_vel || true

echo "Unpausing world:"
ign service -s /world/warehouse_low_friction/control \
  --reqtype ignition.msgs.WorldControl \
  --reptype ignition.msgs.Boolean \
  --timeout 1000 \
  --req 'pause: false' || true

echo "Odometry before command:"
timeout 3s ign topic -e -t /model/agv/odometry | head -35 || true

echo "Publishing forward command..."
ign topic -t /model/agv/cmd_vel -m ignition.msgs.Twist -p 'linear { x: 0.8 } angular { z: 0.0 }'
sleep 2

echo "Odometry after command:"
timeout 3s ign topic -e -t /model/agv/odometry | head -35 || true
