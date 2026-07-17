#!/usr/bin/env bash
set -euo pipefail

export DEBIAN_FRONTEND=noninteractive

if [[ "$(id -u)" -ne 0 ]]; then
  echo "Please run this script as root or with sudo."
  exit 1
fi

if [[ ! -f /etc/os-release ]]; then
  echo "Cannot detect Ubuntu version."
  exit 1
fi

. /etc/os-release
if [[ "${VERSION_ID}" != "22.04" ]]; then
  echo "This installer expects Ubuntu 22.04. Detected: ${PRETTY_NAME}"
  exit 1
fi

apt-get update
apt-get install -y \
  locales \
  curl \
  gnupg \
  lsb-release \
  software-properties-common \
  ca-certificates \
  git \
  build-essential \
  python3-pip \
  python3-venv

locale-gen en_US en_US.UTF-8
update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

add-apt-repository universe -y

curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
  -o /usr/share/keyrings/ros-archive-keyring.gpg

echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu ${UBUNTU_CODENAME} main" \
  > /etc/apt/sources.list.d/ros2.list

apt-get update
apt-get upgrade -y

apt-get install -y \
  ros-humble-desktop \
  ros-humble-ros-gz \
  ros-dev-tools \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-argcomplete

if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
  rosdep init || true
fi
rosdep update || true

cat >/etc/profile.d/ros-humble.sh <<'EOF'
source /opt/ros/humble/setup.bash
export ROS_DISTRO=humble
EOF

if ! grep -q "/opt/ros/humble/setup.bash" /root/.bashrc; then
  echo "source /opt/ros/humble/setup.bash" >> /root/.bashrc
fi

echo "ROS 2 Humble and Gazebo integration packages are installed."
echo "Open a new WSL shell or run: source /opt/ros/humble/setup.bash"
