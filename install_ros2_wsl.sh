#!/usr/bin/env bash
# Installation ROS 2 Jazzy + Gazebo Harmonic sur Ubuntu 24.04 (WSL).
# Lancer dans WSL :   bash install_ros2_wsl.sh
set -e

echo "=========================================================="
echo "  Installation ROS 2 Jazzy + Gazebo Harmonic (Ubuntu 24.04)"
echo "=========================================================="

# 1. Locale UTF-8
sudo apt update
sudo apt install -y locales curl gnupg lsb-release software-properties-common
sudo locale-gen en_US en_US.UTF-8
sudo update-locale LC_ALL=en_US.UTF-8 LANG=en_US.UTF-8
export LANG=en_US.UTF-8

# 2. Ajout du dépôt ROS 2
sudo add-apt-repository -y universe
sudo curl -sSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
     -o /usr/share/keyrings/ros-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] \
http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" \
  | sudo tee /etc/apt/sources.list.d/ros2.list > /dev/null

# 3. Dépôt Gazebo (OSRF)
sudo curl -sSL https://packages.osrfoundation.org/gazebo.gpg \
     -o /usr/share/keyrings/pkgs-osrf-archive-keyring.gpg
echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/pkgs-osrf-archive-keyring.gpg] \
http://packages.osrfoundation.org/gazebo/ubuntu-stable $(lsb_release -cs) main" \
  | sudo tee /etc/apt/sources.list.d/gazebo-stable.list > /dev/null

sudo apt update

# 4. Installation des paquets
sudo apt install -y \
  ros-jazzy-desktop \
  ros-jazzy-navigation2 \
  ros-jazzy-nav2-bringup \
  ros-jazzy-ros-gz \
  ros-jazzy-ros-gz-bridge \
  ros-jazzy-ros-gz-sim \
  ros-jazzy-xacro \
  ros-jazzy-joint-state-publisher-gui \
  ros-jazzy-robot-localization \
  ros-jazzy-tf-transformations \
  gz-harmonic \
  python3-colcon-common-extensions \
  python3-rosdep \
  python3-vcstool \
  xterm \
  build-essential

# 5. rosdep init
sudo rosdep init || true
rosdep update

# 6. ~/.bashrc auto-source
grep -q "source /opt/ros/jazzy/setup.bash" ~/.bashrc \
  || echo "source /opt/ros/jazzy/setup.bash" >> ~/.bashrc
grep -q "export GZ_SIM_RESOURCE_PATH" ~/.bashrc \
  || echo "export GZ_SIM_RESOURCE_PATH=$HOME/ros2_offroad_ugv_ws/src/ugv_gazebo/models:\$GZ_SIM_RESOURCE_PATH" >> ~/.bashrc

echo
echo "=========================================================="
echo "  Installation terminee."
echo "  Recharger : source ~/.bashrc"
echo "  Tester    : ros2 doctor"
echo "=========================================================="
