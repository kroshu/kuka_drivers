# ROS2 KUKA Drivers

This repository combines community-supported drivers with officially supported, open-source packages from [`kuka-ros/kuka_drivers`](https://github.com/kuka-ros/kuka_drivers), included as the `upstream/kuka_drivers` Git submodule. The submodule provides the shared driver core, interfaces, controllers, and RSI-only and mxAutomation + RSI drivers. This repository provides the EKI + RSI, iiQKA EAC, and Sunrise FRI drivers.

For EKI + RSI on KSS or iiQKA.OS2, install or build `kuka_eki_rsi_driver` (included in the `kroshu_drivers` metapackage) and launch it with `ros2 launch kuka_eki_rsi_driver startup.launch.py`. Existing robot descriptions that use the EKI hardware plugin do not need to change.

Use a KUKA driver build that exports the shared RSI hardware target and no longer
registers its own EKI plugin. The EKI launches live in this repository and use
the installed KUKA robot manager and controller configs. Do not overlay this
package on an older KUKA build that still registers the same EKI plugin ID.

ROS2 Distro | Branch | Github CI | SonarCloud
------------ | -------------- | -------------- | --------------
**Jazzy** | [`master`](https://github.com/kroshu/kuka_drivers/tree/master) | [![Build Status](https://github.com/kroshu//kuka_drivers/actions/workflows/industrial_ci_jazzy.yml/badge.svg?branch=master)](https://github.com/kroshu/kuka_drivers/actions/workflows/industrial_ci_jazzy.yml?branch=master) | [![Quality Gate Status](https://sonarcloud.io/api/project_badges/measure?project=kroshu_kuka_drivers&metric=alert_status)](https://sonarcloud.io/dashboard?id=kroshu_kuka_drivers)
**Humble** | [`humble`](https://github.com/kroshu/kuka_drivers/tree/humble) | [![Build Status](https://github.com/kroshu//kuka_drivers/actions/workflows/industrial_ci_humble.yml/badge.svg)](https://github.com/kroshu/kuka_drivers/actions/workflows/industrial_ci_humble.yml) | [![Quality Gate Status](https://sonarcloud.io/api/project_badges/measure?project=kroshu_kuka_drivers&metric=alert_status&branch=humble)](https://sonarcloud.io/dashboard?id=kroshu_kuka_drivers)

## Requirements

The drivers require a system with ROS installed. It is recommended to use Ubuntu 24.04 with ROS Jazzy.

Additionally, there exists a ROS Humble version of the drivers, and its corresponding configuration can be found under the `humble` branch.

Use a client machine with a real-time kernel, as the drivers require cyclic, real-time communication. Windows is not recommended or covered by this documentation.

## Installation

### Installation as binary package

The official drivers are available as binary packages in the `kuka_drivers` metapackage. To install all available robot models, install `kuka_robot_descriptions` as well.

```bash
sudo apt install ros-jazzy-kuka-drivers
sudo apt install ros-jazzy-kuka-robot-descriptions
```

If due to lack of resources this is not intended, it is also possible to install support packages only for a single robot family.
```bash
sudo apt install ros-jazzy-kuka-drivers
sudo apt install ros-jazzy-kuka-agilus-support
```

> [!NOTE]
> As the ROS2 packages are not immediately available via apt after the release, it is possible that the installed version lacks some features already available on the development branch.
> If `kuka_eki_rsi_driver` is not available for your distribution, build it from source.

### Installation from source

The driver can be also built from source. The main advantage of this is to get features before they are released and available for installation. All configuration options should also be available if using the released binary packages.

Create ROS2 workspace (if not already created).

```bash
mkdir -p ~/ros2_ws/src
```

Clone KUKA ROS2 repositories.

```bash
cd ~/ros2_ws/src
git clone --recurse-submodules https://github.com/kroshu/kuka_drivers.git
vcs import --recursive < kuka_drivers/upstream.repos
```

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

Documentation of this project can be found on the repository's [Wiki](https://github.com/kroshu/kuka_drivers/wiki) page.

If you find something confusing, not working, or would like to contribute, please read our [contributing guide](CONTRIBUTING.md) before opening an issue or creating a pull request.
