#!/usr/bin/env bash
# Pre-flight check for the real-rover tests. Run on the NUC before each session.
#
#   ros2 run leo_nav_test check_nuc.sh            # check only
#   ros2 run leo_nav_test check_nuc.sh --install  # also apt-install missing ROS packages
#
# Checks: ROS distro, required packages, lidar device, rover visible on the
# network (/wheel_odom), and whether the rover's gyro odom TF is switched off.

set -uo pipefail
ok()   { echo "  [ OK ] $*"; }
bad()  { echo "  [FAIL] $*"; FAILS=$((FAILS + 1)); }
warn() { echo "  [WARN] $*"; }
FAILS=0

echo "ROS"
if [ "${ROS_DISTRO:-}" = "jazzy" ]; then ok "ROS_DISTRO=jazzy"; else bad "ROS_DISTRO='${ROS_DISTRO:-}' (source /opt/ros/jazzy/setup.bash)"; fi
echo "  ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0 (default)}  - must match the rover and the laptop"

echo "Packages"
PKGS=(nav2_controller nav2_planner nav2_bt_navigator nav2_behaviors nav2_velocity_smoother
      nav2_collision_monitor nav2_lifecycle_manager nav2_regulated_pure_pursuit_controller
      nav2_navfn_planner nav2_map_server slam_toolbox teleop_twist_keyboard leo_nav_test)
MISSING=()
for p in "${PKGS[@]}"; do
  if ros2 pkg prefix "$p" >/dev/null 2>&1; then ok "$p"; else bad "$p missing"; MISSING+=("$p"); fi
done
python3 -c "import numpy, matplotlib" 2>/dev/null && ok "python3 numpy + matplotlib" || { bad "python3-numpy / python3-matplotlib missing"; MISSING+=(python3-numpy python3-matplotlib); }
if [ ${#MISSING[@]} -gt 0 ]; then
  APT=()
  for p in "${MISSING[@]}"; do
    case "$p" in
      leo_nav_test) echo "         -> build it: cd ~/NUC-JETSON/ros2_ws && colcon build --symlink-install --packages-select leo_nav_test" ;;
      python3-*)    APT+=("$p") ;;
      *)            APT+=("ros-jazzy-${p//_/-}") ;;
    esac
  done
  if [ ${#APT[@]} -gt 0 ]; then
    echo "         -> sudo apt install ${APT[*]}"
    if [ "${1:-}" = "--install" ]; then sudo apt update && sudo apt install -y "${APT[@]}"; fi
  fi
fi

echo "Lidar"
# The apt version of rplidar_ros has no A2M12 launch file, so check for the file itself.
RPL=$(ros2 pkg prefix rplidar_ros 2>/dev/null || true)
if [ -n "$RPL" ] && [ -f "$RPL/share/rplidar_ros/launch/rplidar_a2m12_launch.py" ]; then
  ok "rplidar_ros with A2M12 launch file"
else
  bad "rplidar_ros with rplidar_a2m12_launch.py missing (build it from source: docs/SETUP.md part 5)"
fi
if [ -e /dev/rplidar ]; then ok "/dev/rplidar exists"; else bad "/dev/rplidar not found (USB plugged in? udev rule?)"; fi

echo "Rover"
if timeout 8 ros2 topic echo --once /wheel_odom >/dev/null 2>&1; then
  ok "/wheel_odom received from the rover"
else
  bad "no /wheel_odom (rover off? different ROS_DOMAIN_ID? network?)"
fi
STATE=$(timeout 10 ros2 param get /odom_filter publish_tf 2>/dev/null || true)
case "$STATE" in
  *False*) ok "rover gyro odom TF is OFF (odom_filter publish_tf = False)" ;;
  *True*)  bad "rover gyro odom TF is ON -> run: ros2 run leo_nav_test rover_odom_tf.sh off" ;;
  *)       warn "could not read /odom_filter publish_tf" ;;
esac

echo
if [ $FAILS -eq 0 ]; then echo "All checks passed."; else echo "$FAILS check(s) failed."; exit 1; fi
