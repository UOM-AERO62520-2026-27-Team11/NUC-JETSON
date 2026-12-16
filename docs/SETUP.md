# Setup

Do this once per machine. Parts 1 to 6 are for the computer on the rover (NUC or
Jetson Orin Nano); part 7 is for the laptop. Both need **Ubuntu 24.04**.

The NUC is already in use with this code. The Jetson has not been tested yet.

## 1. ROS 2 Jazzy

Skip this if `/opt/ros/jazzy` exists. Otherwise follow the official guide:
<https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html>.
`ros-jazzy-ros-base` is enough on the rover; the laptop needs `ros-jazzy-desktop`.

```bash
sudo apt install -y ros-dev-tools     # colcon and build tools
```

## 2. Install Nav2 and slam_toolbox

```bash
sudo apt-get update
sudo apt-get upgrade -y

# Install nav2 (https://docs.nav2.org/getting_started/index.html)
sudo apt-get install -y ros-jazzy-navigation2
sudo apt-get install -y ros-jazzy-nav2-bringup
sudo apt-get install -y ros-jazzy-nav2-minimal-tb*

# Install slam_toolbox (https://docs.nav2.org/setup_guides/sensors/mapping_localization.html)
sudo apt-get install -y ros-jazzy-slam-toolbox

# Extras for this repo: keyboard driving and result plots
sudo apt-get install -y ros-jazzy-teleop-twist-keyboard python3-matplotlib
```

`nav2-minimal-tb*` is only for the Nav2 TurtleBot demo; our tests don't use it.

## 3. Get the code

The repo is private, so the machine needs GitHub access (`gh auth login`, or a
read-only deploy key).

```bash
git clone https://github.com/UOM-AERO62520-2026-27-Team11/NUC-JETSON.git ~/NUC-JETSON
```

The workspace is `~/NUC-JETSON/ros2_ws`.

**If the machine already has an older workspace** (such as `~/ros2_ws` on our NUC),
leave it where it is but stop sourcing it: remove its line from `~/.bashrc`. If both
are sourced, you can run old code without noticing. Copy any package you still need
from its `src/` into `~/NUC-JETSON/ros2_ws/src/` (source only, then rebuild).

## 4. ROS environment

The rover, the NUC/Jetson and the laptop must all use the **same** values. Check
`~/.bashrc` first and don't add lines that are already there:

```bash
source /opt/ros/jazzy/setup.bash
[ -f ~/NUC-JETSON/ros2_ws/install/setup.bash ] && source ~/NUC-JETSON/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=11
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

`~/.bashrc` only applies to interactive terminals. Set these by hand in scripts
and in one-line `ssh` commands, or they won't see the rover.

## 5. Lidar (RPLidar A2M12)

Based on the course guide
[Using RPLidar with ROS2](https://github.com/UoMMScRobotics/UOMDocumentationForLeoRover/blob/main/Task06_Using_Sensors/RPLidar.md).
Build the driver from source: the apt version (2.1.0) has no launch file for the A2M12.

**Step 1: Clone and build the lidar package**

```bash
cd ~/NUC-JETSON/ros2_ws/src
git clone -b ros2 https://github.com/Slamtec/rplidar_ros.git
git -C rplidar_ros checkout 24cc9b6dea97e045bda1408eaa867ce730fd3fc3   # fixed version, same on every machine
cd ..
colcon build --symlink-install --packages-select rplidar_ros
```

`.gitignore` keeps `rplidar_ros` out of our repo.

**Step 2: Source the workspace**

```bash
source ./install/setup.bash
```

**Step 3: Add the udev rule**

This gives the lidar the fixed name `/dev/rplidar`, which our launch file uses,
and the right permissions (so the guide's `chmod 777 /dev/ttyUSB0` is not needed).

```bash
cd src/rplidar_ros/
source scripts/create_udev_rules.sh
```

Plug the lidar in (replug it if it was already connected) and check:

```bash
ls -l /dev/rplidar
```

If it is missing, try `sudo modprobe cp210x`. "Module not found" means the
kernel has no driver for the lidar's USB adapter (possible on the Jetson).

**Step 4: Test the lidar**

Only one program can use the lidar at a time, so stop `real_base` first if it is running.

With a screen on this machine, this opens RViz with the live scan. Move your hand
around the lidar; the points should follow:

```bash
ros2 launch rplidar_ros view_rplidar_a2m12_launch.py serial_port:=/dev/rplidar
```

Over SSH, without a screen:

```bash
# terminal 1: driver only
ros2 launch rplidar_ros rplidar_a2m12_launch.py serial_port:=/dev/rplidar
# terminal 2
ros2 topic hz /scan                     # about 10 Hz
ros2 run rplidar_ros rplidar_client     # prints angle and distance of every beam
```

To see that scan on the laptop, run `rviz2`, set **Fixed Frame** to `laser` and add
a **LaserScan** display on `/scan`.

This only shows that the lidar works, not that it is mounted the right way round.
[RUNNING.md](../ros2_ws/src/leo_nav_test/docs/RUNNING.md) part C2 checks the mounting direction. Press
Ctrl-C when you are done.

## 6. Build and check

The rover and this computer stamp their data separately, so both clocks must be
synchronised: `timedatectl | grep synchronized` must say `yes`.

```bash
cd ~/NUC-JETSON/ros2_ws
colcon build --symlink-install --packages-skip leo_nav_test_rviz
source install/setup.bash
ros2 pkg prefix leo_nav_test            # must be inside ~/NUC-JETSON/ros2_ws/install
ros2 run leo_nav_test check_nuc.sh      # rover on, lidar plugged in
```

A FAIL for the "rover gyro odom TF" is normal after a rover reboot.
[RUNNING.md](../ros2_ws/src/leo_nav_test/docs/RUNNING.md) part C1 turns it off.

**If the lidar is mounted somewhere else** (for example on the Jetson instead of
the NUC), measure its position and pass it in. Defaults, from `base_link`:

```bash
ros2 launch leo_nav_test real_base.launch.py lidar_x:=0.10 lidar_y:=0.0 lidar_z:=0.0435 lidar_yaw:=-1.5708
```

Then do the "first time only" checks in [RUNNING.md](../ros2_ws/src/leo_nav_test/docs/RUNNING.md) part C2.

## 7. Laptop (RViz and E-Stop panel)

Do parts 1 to 4 (the lidar driver is not needed), then build **both** packages:

```bash
cd ~/NUC-JETSON/ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch leo_nav_test rviz.launch.py frame:=odom     # frame:=map for test 3
```

Open a new terminal after the first build, or RViz won't find the E-Stop panel.
To see the rover model in RViz, `leo_description` must also be installed.

**Simulation (RUNNING.md part A) does not work from this repo alone yet.** It also
needs the Leo simulator packages plus local changes to them (the `leo_room` world
and the simulated lidar) that exist only in `~/leosim_ws` on the original laptop.
