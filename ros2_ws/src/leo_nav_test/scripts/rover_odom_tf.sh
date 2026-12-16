#!/usr/bin/env bash
# Switch the Leo Rover's own odom -> base_footprint TF (LeoOS odom_filter node,
# wheels + uncalibrated gyro) OFF or back ON.
#
# Why: the nav tests use WHEEL-ONLY odometry. real_base.launch.py publishes
# odom -> base_footprint from /wheel_odom, and a TF frame must have exactly one
# publisher, so odom_filter has to stop publishing it. /merged_odom (the topic)
# keeps being published either way; only the TF changes.
#
# RUNTIME (recommended; run on the NUC or laptop, rover must be on and visible):
#   rover_odom_tf.sh off      # odom_filter stops publishing the TF
#   rover_odom_tf.sh on       # UNDO: odom_filter publishes it again
#   rover_odom_tf.sh status
#   A runtime change is lost when the rover reboots or `ros-restart` is run,
#   so after any rover restart the rover is back to stock behaviour.
#
# PERSISTENT (optional; run ON THE ROVER's Raspberry Pi, needs sudo):
#   rover_odom_tf.sh persist-off   # add publish_odom_tf=false to the LeoOS launch file
#   rover_odom_tf.sh persist-on    # UNDO: restore the exact original file from the backup
#   then restart the rover's ROS nodes:  ros-restart   (or reboot)
#
# Installed with the package:  ros2 run leo_nav_test rover_odom_tf.sh <command>

set -euo pipefail

NODE=/odom_filter
LAUNCH_CANDIDATES=(${LEO_LAUNCH_FILE:-} /etc/ros/robot.launch.xml /etc/ros/robot.launch)
SUDO=${SUDO-sudo}   # SUDO= (empty) to run without sudo, e.g. for testing on a copy
BACKUP_SUFFIX=.leo_nav_test.bak

usage() { sed -n '2,25p' "$0" | sed 's/^# \{0,1\}//'; exit 1; }

need_ros2() {
  command -v ros2 >/dev/null || { echo "ros2 not found: source /opt/ros/jazzy/setup.bash first"; exit 1; }
}

get_state() {   # prints True / False / UNKNOWN
  local out
  out=$(timeout 10 ros2 param get "$NODE" publish_tf 2>/dev/null || true)
  case "$out" in
    *True*)  echo True ;;
    *False*) echo False ;;
    *)       echo UNKNOWN ;;
  esac
}

runtime_set() {   # $1 = true | false
  need_ros2
  echo "Setting $NODE publish_tf := $1 ..."
  if ! timeout 15 ros2 param set "$NODE" publish_tf "$1"; then
    echo "FAILED: cannot reach $NODE. Is the rover on, and are you on its network"
    echo "with the same ROS_DOMAIN_ID? (check: ros2 node list | grep odom_filter)"
    exit 2
  fi
  local s; s=$(get_state)
  echo "Now: publish_tf = $s"
  if [ "$1" = true ]; then
    echo
    echo "NOTE: if real_base.launch.py (wheel_odom_tf) is still running, stop it now,"
    echo "      otherwise odom -> base_footprint has two publishers."
  fi
}

find_launch_file() {
  for f in "${LAUNCH_CANDIDATES[@]}"; do
    [ -n "$f" ] && [ -f "$f" ] && { echo "$f"; return 0; }
  done
  echo "No LeoOS launch file found (looked for: ${LAUNCH_CANDIDATES[*]})." >&2
  echo "Run persist-* on the rover's Raspberry Pi, or use the runtime 'off'/'on'." >&2
  exit 3
}

persist_off() {
  local f; f=$(find_launch_file)
  local backup="$f$BACKUP_SUFFIX"
  local tmp; tmp=$(mktemp)
  if [ -f "$backup" ]; then
    echo "Backup $backup already exists (persist-off was run before); keeping it."
  fi
  python3 - "$f" "$tmp" false <<'PY'
import sys
import xml.etree.ElementTree as ET
src, dst, value = sys.argv[1], sys.argv[2], sys.argv[3]
tree = ET.parse(src, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
incs = [e for e in tree.iter('include') if 'leo_bringup.launch.xml' in e.get('file', '')]
if len(incs) != 1:
    sys.exit(f'Expected exactly one <include file=".../leo_bringup.launch.xml"> in {src}, '
             f'found {len(incs)}. Not touching it - edit by hand: add '
             f'<arg name="publish_odom_tf" value="{value}"/> inside that include.')
inc = incs[0]
arg = next((a for a in inc.findall('arg') if a.get('name') == 'publish_odom_tf'), None)
if arg is None:
    kids = list(inc)
    arg = ET.SubElement(inc, 'arg', {'name': 'publish_odom_tf', 'value': value})
    if kids:                       # copy the indentation of the existing <arg> lines
        arg.tail = kids[-1].tail
        kids[-1].tail = inc.text
    else:                          # <include .../> had no children
        inc.text, arg.tail = '\n    ', '\n  '
else:
    arg.set('value', value)
tree.write(dst, encoding='unicode'); open(dst, 'a').write('\n')
print(f'publish_odom_tf -> {value} in the leo_bringup include')
PY
  [ -f "$backup" ] || $SUDO cp -p "$f" "$backup"
  $SUDO cp "$tmp" "$f"
  rm -f "$tmp"
  echo
  echo "Changed $f  (original saved as $backup)"
  echo "--- diff ---"; diff -u "$backup" "$f" || true
  echo
  echo "Now restart the rover's ROS nodes:  ros-restart   (or: sudo reboot)"
  echo "Undo later with:  rover_odom_tf.sh persist-on"
}

persist_on() {
  local f; f=$(find_launch_file)
  local backup="$f$BACKUP_SUFFIX"
  if [ -f "$backup" ]; then
    $SUDO cp -p "$backup" "$f"
    $SUDO rm -f "$backup"
    echo "Restored the original $f from $backup."
  else
    echo "No backup ($backup) - setting publish_odom_tf back to true instead."
    local tmp; tmp=$(mktemp)
    python3 - "$f" "$tmp" <<'PY'
import sys
import xml.etree.ElementTree as ET
src, dst = sys.argv[1], sys.argv[2]
tree = ET.parse(src, parser=ET.XMLParser(target=ET.TreeBuilder(insert_comments=True)))
n = 0
for inc in tree.iter('include'):
    for a in inc.findall('arg'):
        if a.get('name') == 'publish_odom_tf':
            a.set('value', 'true'); n += 1
tree.write(dst, encoding='unicode'); open(dst, 'a').write('\n')
print(f'{n} publish_odom_tf arg(s) set to true' if n else 'publish_odom_tf not set - already stock')
PY
    $SUDO cp "$tmp" "$f"; rm -f "$tmp"
  fi
  echo "Now restart the rover's ROS nodes:  ros-restart   (or: sudo reboot)"
}

case "${1:-}" in
  off)         runtime_set false ;;
  on)          runtime_set true ;;
  status)      need_ros2; echo "$NODE publish_tf = $(get_state)  (True = rover gyro TF active, False = off)" ;;
  persist-off) persist_off ;;
  persist-on)  persist_on ;;
  *)           usage ;;
esac
