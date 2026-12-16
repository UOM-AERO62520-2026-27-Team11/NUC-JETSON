# leo_nav_test: preliminary navigation tests for the Leo Rover

Three small tests that give evidence the Leo Rover (RPLidar A2M12 on top of the
NUC, ROS 2 Jazzy) can:

| Test | What it shows | Map? | Avoids obstacles? | Odometry |
|---|---|---|---|---|
| **1. Go to a pose** | drives to a target you click in RViz | no | **no** (safety stop only) | wheels only |
| **2. Mapping** | builds a map while it drives to the goals you click | builds one | no (safety stop only) | wheels only |
| **3. SLAM + Nav2** | plans a path on the live map and drives around obstacles | builds one | **yes** (plans around) | wheels + SLAM |

Every test runs in **Gazebo** (laptop) and on the **real rover** (NUC) with the
same files. Only the `sim:=true|false` argument changes. A lidar
**safety stop** is always on, and all speeds are kept low (0.15 m/s, 0.5 rad/s).

## Documentation

| Read this | For |
|---|---|
| [HOW_IT_WORKS.md](docs/HOW_IT_WORKS.md) | High-level logic, diagrams, what each node does |
| [RUNNING.md](docs/RUNNING.md) | Step-by-step commands: simulation, then the real rover |
| [TEST_PROCEDURE.md](docs/TEST_PROCEDURE.md) | Pass criteria, test protocol, results sheet, simulation results |
| [CONCERNS.md](docs/CONCERNS.md) | Risks, limits and things to check before trusting a result |
| [SETUP.md](../../../docs/SETUP.md) (repo root) | Installing and configuring a machine |

## Quick start (simulation, laptop)

```bash
cd ~/leosim_ws && colcon build --symlink-install --packages-select leo_nav_test
source install/setup.bash

# terminal 1: Gazebo + rover
ros2 launch leo_nav_test sim.launch.py
# terminal 2: pick ONE test
ros2 launch leo_nav_test test1_goto.launch.py        # test 1: click "2D Goal Pose" in RViz
ros2 launch leo_nav_test test3_slam_nav.launch.py    # test 3: click "2D Goal Pose" in RViz
# test 2 = test 1 in terminal 2 + SLAM in terminal 3, see docs/RUNNING.md part A3
```

## Quick start (real rover)

```bash
# NUC (once per rover boot)
ros2 run leo_nav_test check_nuc.sh
ros2 run leo_nav_test rover_odom_tf.sh off          # undo: rover_odom_tf.sh on
ros2 launch leo_nav_test real_base.launch.py
ros2 launch leo_nav_test test1_goto.launch.py sim:=false
# laptop
ros2 launch leo_nav_test rviz.launch.py frame:=odom  # frame:=map for test 3
```

Results go to `~/leo_nav_test_results/`: one CSV row per goal plus the robot's
path. Draw them with `ros2 run leo_nav_test plot_results <file>_traj.csv [--map <map>.yaml]`.

## Package layout

```
launch/        sim.launch.py, real_base.launch.py, test1/2/3, rviz.launch.py
config/        nav2_test1_odom.yaml, nav2_test3_slam.yaml, safety.yaml, slam_toolbox.yaml
behavior_trees test1_goto.xml (no recovery), test3_slam_nav.xml (replan + clear/wait)
leo_nav_test/  scan_footprint_filter, wheel_odom_tf, estop_gate, nav_test_logger, plot_results, launch_helpers
scripts/       rover_odom_tf.sh (switch + undo), save_map.sh, check_nuc.sh
urdf/          leo_nav_sim.urdf.xacro (stock sim robot + ground-truth plugin)
rviz/          nav_test.rviz
docs/          the documents above, img/, sim_results/
```

The RViz **E-Stop** panel is a separate package, `../leo_nav_test_rviz` (C++). It is
needed only where RViz runs (the laptop): `colcon build --packages-select leo_nav_test_rviz`.
