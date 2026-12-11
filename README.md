# ROS2 KUKA Drivers

This repository combines community-supported drivers with officially supported packages from [`kuka-ros/kuka_drivers`](https://github.com/kuka-ros/kuka_drivers), included as the `upstream/kuka_drivers` Git submodule. The submodule provides the shared driver core, interfaces, controllers, and RSI-only and mxAutomation + RSI drivers. This repository provides the EKI + RSI, iiQKA EAC, and Sunrise FRI drivers.

For EKI + RSI on KSS or iiQKA.OS2, build `kuka_eki_rsi_driver` (included in the `kroshu_drivers` metapackage) and launch it with `ros2 launch kuka_eki_rsi_driver startup.launch.py`. Existing EKI robot descriptions do not need to change.

Use the pinned KUKA Humble driver, which exports the shared RSI hardware target and no longer registers its own EKI plugin. Do not overlay this package on an older KUKA build that still registers the same plugin ID.

ROS2 Distro | Branch | Github CI | SonarCloud
------------ | -------------- | -------------- | --------------
**Jazzy** | [`master`](https://github.com/kuka-ros/kuka_drivers/tree/master) | [![Build Status](https://github.com/kuka-ros/kuka_drivers/actions/workflows/industrial_ci_jazzy.yml/badge.svg?branch=master)](https://github.com/kuka-ros/kuka_drivers/actions/workflows/industrial_ci_jazzy.yml?branch=master) | [![Quality Gate Status](https://sonarcloud.io/api/project_badges/measure?project=kuka-ros_kuka_drivers&metric=alert_status)](https://sonarcloud.io/dashboard?id=kuka-ros_kuka_drivers)
**Humble** | [`humble`](https://github.com/kuka-ros/kuka_drivers/tree/humble) | [![Build Status](https://github.com/kuka-ros/kuka_drivers/actions/workflows/industrial_ci_humble.yml/badge.svg?branch=humble)](https://github.com/kuka-ros/kuka_drivers/actions/workflows/industrial_ci_humble.yml?branch=humble) | [![Quality Gate Status](https://sonarcloud.io/api/project_badges/measure?project=kuka-ros_kuka_drivers&metric=alert_status&branch=humble)](https://dashboard.sonarcloud.io?id=kuka-ros_kuka_drivers)

## Requirements

The drivers require a system with ROS installed. It is recommended to use Ubuntu 22.04 with ROS Humble.

It is also recommended to use a client machine with a real-time kernel, as all three drivers require cyclic, real-time communication. Due to the real-time requirement, Windows systems are not recommended and covered in the documentation.

## Installation

### Installation as binary package

The official drivers are available as binary packages in the `kuka_drivers` metapackage. To install all available robot models, install `kuka_robot_descriptions` as well. Build `kuka_eki_rsi_driver` from source if it is not available for your distribution.

```bash
sudo apt install ros-humble-kuka-drivers
sudo apt install ros-humble-kuka-robot-descriptions
```

If due to lack of resources this is not intended, it is also possible to install support packages only for a single robot family.
```bash
sudo apt install ros-humble-kuka-drivers
sudo apt install ros-humble-kuka-agilus-support
```

> [!NOTE]
> As the ROS2 packages are not immediately available via apt after the release, it is possible that the installed version lacks some features already available on the development branch.

### Installation from source

The driver can be also built from source. The main advantage of this is to get features before they are released and available for installation. All configuration options should also be available if using the released binary packages.

Create ROS2 workspace (if not already created).

```bash
mkdir -p ~/ros2_ws/src
```

Clone KUKA ROS2 repositories.

```bash
cd ~/ros2_ws/src
git clone --recurse-submodules -b humble https://github.com/kroshu/kuka_drivers.git
vcs import --recursive < kuka_drivers/upstream.repos
```

The community SDK includes the EKI SDK and the official SDK submodule.

Install and initialize rosdep (if not already done)

```bash
sudo apt install python3-rosdep
sudo rosdep init
```

Install dependencies using `rosdep`.

```bash
cd ~/ros2_ws
rosdep update
sudo apt upgrade
rosdep install --from-paths . --ignore-src --rosdistro $ROS_DISTRO -y
```

Build all packages in workspace.

```bash
cd ~/ros2_ws
colcon build
```

Source workspace.

```bash
# Replace ".bash" with your shell if you're not using bash
# Possible values are: setup.bash, setup.sh, setup.zsh
source ~/ros2_ws/install/setup.bash
```

## Getting Started

Documentation of this project can be found in the [doc/wiki](doc/wiki/Home.md) folder.

If you find something confusing, not working, or would like to contribute, please read our [contributing guide](CONTRIBUTING.md) before opening an issue or creating a pull request.
