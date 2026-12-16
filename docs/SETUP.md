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

## 2. Required packages (Nav2, SLAM, lidar)

```bash
sudo apt update && sudo apt install -y \
  ros-jazzy-nav2-controller ros-jazzy-nav2-planner ros-jazzy-nav2-bt-navigator \
  ros-jazzy-nav2-behaviors ros-jazzy-nav2-velocity-smoother ros-jazzy-nav2-collision-monitor \
  ros-jazzy-nav2-lifecycle-manager ros-jazzy-nav2-regulated-pure-pursuit-controller \
  ros-jazzy-nav2-navfn-planner ros-jazzy-nav2-map-server \
  ros-jazzy-slam-toolbox ros-jazzy-teleop-twist-keyboard \
  ros-jazzy-rmw-fastrtps-cpp python3-numpy python3-matplotlib
```

| Package | Used for |
|---|---|
| `nav2_*` | path planning, driving to a goal, speed limit, lidar safety stop |
| `slam_toolbox` | building the map (tests 2 and 3) |

The lidar driver is **not** in this list: the apt version (2.1.0) has no launch
file for our A2M12. Part 3 gets the manufacturer's source instead.

## 3. Get the code

The repo is private, so the machine needs GitHub access (`gh auth login`, or a
read-only deploy key).

```bash
git clone https://github.com/UOM-AERO62520-2026-27-Team11/NUC.git ~/NUC
```

The documents use the path `~/ros2_ws`, so link it to the repo:

```bash
[ -e ~/ros2_ws ] && mv ~/ros2_ws ~/ros2_ws_old    # keeps an existing workspace as a backup
ln -s ~/NUC/ros2_ws ~/ros2_ws
```

Then download the lidar driver, at a fixed version, into the workspace:

```bash
cd ~/ros2_ws/src
git clone -b ros2 https://github.com/Slamtec/rplidar_ros.git
git -C rplidar_ros checkout 24cc9b6dea97e045bda1408eaa867ce730fd3fc3
```

`.gitignore` keeps it out of our repo. The laptop doesn't need it.

On the NUC, the old workspace also holds packages that are not in this repo.
Copy any you still need from `~/ros2_ws_old/src` (source only, then rebuild).

## 4. ROS environment

The rover, the NUC/Jetson and the laptop must all use the **same** values. Check
`~/.bashrc` first and don't add lines that are already there:

```bash
source /opt/ros/jazzy/setup.bash
[ -f ~/ros2_ws/install/setup.bash ] && source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=11
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
```

`~/.bashrc` only applies to interactive terminals. Set these by hand in scripts
and in one-line `ssh` commands, or they won't see the rover.

## 5. Lidar and clock

Give the lidar the fixed name `/dev/rplidar`:

```bash
echo 'KERNEL=="ttyUSB*", ATTRS{idVendor}=="10c4", ATTRS{idProduct}=="ea60", MODE:="0777", SYMLINK+="rplidar"' \
  | sudo tee /etc/udev/rules.d/rplidar.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
ls -l /dev/rplidar      # lidar plugged in
```

If it is missing, try `sudo modprobe cp210x`. "Module not found" means the
kernel has no driver for the lidar's USB adapter (possible on the Jetson).

The rover and this computer stamp their data separately, so both clocks must be
synchronised: `timedatectl | grep synchronized` must say `yes`.

## 6. Build and check

```bash
cd ~/ros2_ws
colcon build --symlink-install --packages-skip leo_nav_test_rviz
source install/setup.bash
ros2 run leo_nav_test check_nuc.sh      # rover on, lidar plugged in
```

A FAIL for the "rover gyro odom TF" is normal after a rover reboot. RUNNING.md
part C1 turns it off.

**If the lidar is mounted somewhere else** (for example on the Jetson instead of
the NUC), measure its position and pass it in. Defaults, from `base_link`:

```bash
ros2 launch leo_nav_test real_base.launch.py lidar_x:=0.10 lidar_y:=0.0 lidar_z:=0.0435 lidar_yaw:=-1.5708
```

Then do the "first time only" checks in [RUNNING.md](RUNNING.md) part C2.

## 7. Laptop (RViz and E-Stop panel)

Do parts 1, 3 and 4, then install RViz's extras and build **both** packages:

```bash
sudo apt install -y ros-jazzy-nav2-rviz-plugins ros-jazzy-slam-toolbox qtbase5-dev
cd ~/ros2_ws && colcon build --symlink-install && source install/setup.bash
ros2 launch leo_nav_test rviz.launch.py frame:=odom     # frame:=map for test 3
```

Open a new terminal after the first build, or RViz won't find the E-Stop panel.
To see the rover model in RViz, `leo_description` must also be installed.

**Simulation (RUNNING.md part A) does not work from this repo alone yet.** It also
needs the Leo simulator packages plus local changes to them (the `leo_room` world
and the simulated lidar) that exist only in `~/leosim_ws` on the original laptop.
