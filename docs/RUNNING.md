# Running the tests

Part A is simulation (laptop only). Part B sets up the real rover, and Part C
runs the tests on it. Part D undoes the rover change afterwards.

"NUC" below means whichever computer is on the rover: the NUC or the Jetson.

Every terminal needs (SETUP.md puts this in `~/.bashrc`):

```bash
source /opt/ros/jazzy/setup.bash
source ~/leosim_ws/install/setup.bash     # on the NUC: ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=11                   # same on rover, NUC/Jetson and laptop
```

---

## A. Simulation (laptop)

### A0. Build (once, and after pulling changes)

```bash
cd ~/leosim_ws
colcon build --symlink-install --packages-select leo_nav_test
source install/setup.bash
```

With `--symlink-install`, edits to YAML, launch, XML and Python files take effect
on the next launch without rebuilding. Only *new* files need a rebuild.

### A1. Start Gazebo (keep it running for all tests)

```bash
ros2 launch leo_nav_test sim.launch.py              # gui:=false for no Gazebo window
```

It loads `leo_room.sdf` (an 8 × 8 m room with two boxes and two pillars) and
spawns the rover at (0, 0) facing +x. Other start poses: `x:=1.0 y:=-0.5 yaw:=1.57`.

Useful obstacles in that world (world coordinates):

| Object | Centre | Size |
|---|---|---|
| box_1 | (2.0, 1.0) | 0.5 × 0.5 m |
| pillar_1 | (1.5, −1.5) | radius 0.2 m |
| box_2 | (−1.5, −2.0) | 1.0 × 0.4 m |
| pillar_2 | (−2.0, 2.0) | radius 0.15 m |

### A2. Test 1: go to a pose

```bash
ros2 launch leo_nav_test test1_goto.launch.py
```

RViz opens with **Fixed Frame = odom**. Wait for `Managed nodes are active` in
the terminal, then:

1. Click **2D Goal Pose** in the toolbar, click the target on the grid and drag
   to set the heading.
2. The robot turns towards the goal, drives, slows down, and turns to the
   heading. The terminal prints e.g.
   `Run 1: SUCCEEDED in 14.5 s, drove 1.55 m | estimated error 4.3 cm / 2.6 deg | TRUE error 4.4 cm / 2.7 deg | odom drift 0.0 cm / 0.1 deg`
3. To see the safety stop: put a goal so the robot has to pass right next to
   (or turn beside) box_1, e.g. (2.0, 0.5) facing +y. It stops, then aborts after
   15 s. It never steers around.

Grid squares are 0.5 m. Send goals with the **2D Goal Pose** tool, not the Nav2
panel: the logger reads the goal from `/goal_pose`.

### A3. Test 2: mapping

Test 2 is test 1 (go to clicked goals on wheel odometry, no avoidance) with
slam_toolbox running next to it. The map plays no part in steering.

```bash
# terminal 2: test 1 (Nav2 on wheel odometry + safety stop + RViz in odom)
ros2 launch leo_nav_test test1_goto.launch.py
# terminal 3: SLAM only
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=true \
  slam_params_file:=$(ros2 pkg prefix leo_nav_test)/share/leo_nav_test/config/slam_toolbox.yaml
```

Do **not** also start a second copy of the safety stop (only one `collision_monitor`
may run). The **SLAM map** appears in the same RViz window. Send short straight
legs with **2D Goal Pose**, routing around obstacles yourself (no avoidance),
and keep each leg at least 0.5 m from obstacles. **Finish where you started**
(closes the loop), then save:

```bash
ros2 run leo_nav_test save_map.sh sim_room          # -> ~/leo_nav_test_results/maps/
```

Use RViz's **Measure** tool to check a known distance in the map (the room is
7.9 m wall-to-wall inside).

### A4. Test 3: SLAM + Nav2

```bash
ros2 launch leo_nav_test test3_slam_nav.launch.py
```

RViz opens with **Fixed Frame = map**. Nav2 waits about 5 s for SLAM, then
`Managed nodes are active`. Send goals with **2D Goal Pose**. Goals that make
it plan around something (start at the origin):

| Goal (x, y, heading) | Why |
|---|---|
| (2.65, 1.32, 0°) | directly behind box_1 |
| (0, 0, 180°) | back to start, box_1 in the way |
| (2.1, −2.1, −90°) | behind pillar_1 |

Then save the map (`save_map.sh`) as the test 3 map.

### A5. Plot the results

```bash
ls ~/leo_nav_test_results/
ros2 run leo_nav_test plot_results ~/leo_nav_test_results/test3_slam_nav_<stamp>_traj.csv \
    --map ~/leo_nav_test_results/maps/<name>.yaml
```

Only pass `--map` for test 3 (both are in the map frame). Test 1 is in odom, so
plot it without a map. Example output: [img/sim_test3_paths.png](img/sim_test3_paths.png).

### Switching tests

Stop the test with Ctrl-C and start the next one. Gazebo can keep running; each
logger lines its ground truth up with the robot's pose when it starts. For a
clean start (robot back at the origin, odometry reset), restart `sim.launch.py` too.

---

## B. Real rover: one-time setup

### B1. Install and build

Follow [SETUP.md](SETUP.md) once on the NUC or Jetson, and once on the laptop.

### B2. Re-measure the robot (5 minutes, worth it)

- **Footprint** with the NUC and lidar on it. If it is larger than 0.48 × 0.46 m,
  update `footprint` in both `config/nav2_test*.yaml` files and the
  `scan_footprint_filter` box in the launch files.
- **Lidar height** above the floor. Only obstacles taller than this are seen
  (see CONCERNS.md).

---

## C. Real rover: each session

### C1. Pre-flight (NUC)

```bash
ros2 run leo_nav_test check_nuc.sh
ros2 run leo_nav_test rover_odom_tf.sh off      # rover stops publishing its gyro-based odom TF
ros2 run leo_nav_test rover_odom_tf.sh status   # -> publish_tf = False
```

`off` lasts until the rover reboots or restarts its ROS nodes, so re-run it after
every rover restart. (For a permanent change see Part D.)

### C2. Base (NUC, terminal 1, keep running)

```bash
ros2 launch leo_nav_test real_base.launch.py
```

Expect `Laser in base_footprint: x=0.100 y=0.000 yaw=-90.0 deg` and
`OK: odom_filter TF is off, wheels are the only odom source`.
If you see `odom_filter is ALSO publishing ...` (ERROR), run `rover_odom_tf.sh off`.

**First time only: check the lidar orientation.** Start RViz on the laptop
(`ros2 launch leo_nav_test rviz.launch.py frame:=odom`), stand in front of the
rover, and check the red lidar points show you **in front of** the robot model.
If you appear on its side, `lidar_yaw` is wrong.

**First time only: check the safety stop.** Run test 1 with the robot on a stand
(wheels off the ground) or in open space. Send a goal 1 m ahead, then put a box
or your foot 30 cm in front: the wheels must stop.

**First time only: check the E-Stop.** Send a goal 1 m ahead, press **STOP** in
RViz's E-Stop panel: the wheels must stop at once and the status must read
*STOPPED (confirmed)*. Press **Resume**, then send a new goal. The laptop needs the
panel package built once: `cd ~/leosim_ws && colcon build --symlink-install --packages-select leo_nav_test_rviz`.

### C3. Run a test (NUC, terminal 2) + RViz (laptop)

| Test | NUC | Laptop |
|---|---|---|
| 1 | `ros2 launch leo_nav_test test1_goto.launch.py sim:=false` | `ros2 launch leo_nav_test rviz.launch.py frame:=odom` |
| 2 | `ros2 launch leo_nav_test test1_goto.launch.py sim:=false` **and**, in terminal 3, the slam_toolbox command below | `ros2 launch leo_nav_test rviz.launch.py frame:=odom` |
| 3 | `ros2 launch leo_nav_test test3_slam_nav.launch.py sim:=false` | `ros2 launch leo_nav_test rviz.launch.py frame:=map` |

Test 2, NUC terminal 3 (SLAM only, next to test 1):

```bash
ros2 launch slam_toolbox online_async_launch.py use_sim_time:=false \
  slam_params_file:=$(ros2 pkg prefix leo_nav_test)/share/leo_nav_test/config/slam_toolbox.yaml
```

The SLAM map shows in the same RViz window (Fixed Frame `odom`); send goals from
there as in test 1. At the end: `ros2 run leo_nav_test save_map.sh real_test2`.

For tests 1 and 3, put **tape marks** on the floor: a start mark (robot centre +
a heading line) and a mark for each goal. For each run:

1. Place the rover on the start mark, **reset its odometry**, **then** start the
   test launch. The rover's `/wheel_odom` counts from when the rover booted, not
   from the test start, so without the reset the origin of `odom` / `map` is
   somewhere else on the floor:

   ```bash
   ros2 service call /reset_odometry std_srvs/srv/Trigger   # odom_filter + firmware -> (0, 0, 0)
   ros2 topic echo --once /wheel_odom | grep -A3 position   # check: x, y ~ 0
   ```
2. Send the goal at the taped position. 1 grid square in RViz = 0.5 m, so measure
   the goal coordinates relative to the start mark beforehand.
3. When it stops, measure the robot centre to the goal mark (cm) and the heading
   error (°), and write them in the CSV columns `measured_err_xy_cm` and
   `measured_err_yaw_deg` (see TEST_PROCEDURE.md).

### C4. Copy results back (laptop)

```bash
rsync -av team-11@10.0.0.10:leo_nav_test_results/ ~/leo_nav_test_results_rover/
```

---

## D. Undo the rover change

```bash
# runtime switch (what C1 did)
ros2 run leo_nav_test rover_odom_tf.sh on       # or simply reboot the rover
```

Stop `real_base.launch.py` first, otherwise the transform has two publishers again.

**Optional permanent switch** (survives reboots; run **on the rover's Raspberry Pi**):

```bash
ros2 run leo_nav_test rover_odom_tf.sh persist-off   # edits /etc/ros/robot.launch(.xml), keeps a backup
ros-restart                                          # LeoOS alias, or reboot
# undo: restores the original file byte-for-byte from the backup
ros2 run leo_nav_test rover_odom_tf.sh persist-on && ros-restart
```

`persist-off` adds `<arg name="publish_odom_tf" value="false"/>` to the
`leo_bringup.launch.xml` include and shows the diff. It refuses to edit a file it
doesn't recognise. The package must be on the Pi for `ros2 run`; otherwise copy
`scripts/rover_odom_tf.sh` there and run it with `bash`.
