#!/usr/bin/env bash
set -eo pipefail

source /opt/ros/humble/setup.bash
source "${HOME}/agv_ws/install/setup.bash"

# WSLg + Gazebo Fortress can crash on some GPU/OpenGL paths.
# Software rendering is slower but stable for this project scale.
export LIBGL_ALWAYS_SOFTWARE=1
export SVGA_VGPU10=0

ign gazebo --render-engine ogre "${HOME}/agv_ws/src/agv_low_friction/worlds/warehouse_low_friction.sdf"
