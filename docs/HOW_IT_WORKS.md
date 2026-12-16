# How the tests work

The diagrams use Mermaid. They render on GitHub and in VS Code with the
"Markdown Preview Mermaid Support" extension.

## 1. The big picture

Three computers are involved on the real rover. In simulation, Gazebo replaces
the rover and the lidar, and everything runs on the laptop.

```mermaid
flowchart LR
  subgraph PI["Rover Raspberry Pi (LeoOS, unchanged)"]
    FW["firmware bridge<br/>/wheel_odom, /imu"]
    RSP["robot_state_publisher<br/>robot body TF"]
    OF["odom_filter<br/>/merged_odom<br/><b>TF switched OFF</b>"]
    MOT["motors<br/>(subscribe /cmd_vel)"]
  end
  subgraph NUC["NUC (on the rover)"]
    LID["RPLidar driver<br/>/scan"]
    WTF["wheel_odom_tf<br/>TF odom→base_footprint"]
    SF["scan_footprint_filter<br/>/scan_filtered"]
    NAV["test 1 / 2 / 3<br/>Nav2, slam_toolbox,<br/>safety stop, logger"]
  end
  subgraph LAP["Laptop"]
    RV["RViz<br/>goals + display"]
  end
  FW --> WTF --> NAV
  LID --> SF --> NAV
  NAV -- "/cmd_vel" --> MOT
  RV -- "/goal_pose" --> NAV
  NAV -- "map, costmaps, paths" --> RV
```

| Piece | Real rover | Simulation |
|---|---|---|
| Robot + motors | Leo firmware | Gazebo DiffDrive plugin |
| Lidar | RPLidar A2M12 on top of the NUC, 0° points **right** (fixed in TF) | `gpu_lidar` from `leo_lidar_sim.xacro`, 0° points forward |
| Wheel odometry | `/wheel_odom` → `wheel_odom_tf` → TF | Gazebo publishes `/odom` + TF directly |
| Ground truth | none, so you **measure with tape** | `/sim/ground_truth` (Gazebo plugin) |
| Where nodes run | NUC (RViz on the laptop) | laptop |

## 2. Coordinate frames (TF)

```mermaid
flowchart TD
  MAP["map"] -- "slam_toolbox<br/>(tests 2, 3 only)" --> ODOM["odom"]
  ODOM -- "wheel odometry<br/>real: wheel_odom_tf / sim: Gazebo" --> BF["base_footprint"]
  BF -- "robot_state_publisher" --> BL["base_link"]
  BL -- "static TF (real_base) / URDF (sim)" --> LF["laser_frame"]
```

- **odom**: where the wheels think the robot is. It starts at the robot's start
  pose, is smooth, and drifts over time.
- **map** (tests 2 and 3): slam_toolbox matches each lidar scan to the map and
  publishes the correction `map → odom`. The map's origin is the robot's start
  pose, so **there is no initial pose to set** in any test.
- Test 1 has no `map` frame at all. Everything, including your goal, is in `odom`.

Why the rover's own odometry TF is switched off: LeoOS's `odom_filter` takes its
heading from the IMU gyro, which has a −0.62°/s bias (see the mount
analysis). A frame can only have one parent publisher, so `rover_odom_tf.sh off`
stops it and `wheel_odom_tf` publishes the wheels-only version instead.
`wheel_odom_tf` checks this every 5 s and logs an ERROR if both are publishing.

## 3. The safety layer (all tests)

Every velocity command passes through three gates before the motors:

```
Nav2 controller ──cmd_vel_nav──► velocity_smoother ──cmd_vel_smoothed──► collision_monitor ──cmd_vel_safe──► estop_gate ──cmd_vel──► motors
  (tests 1, 2, 3)                max 0.15 m/s, 0.5 rad/s                    STOP if lidar points               STOP while the RViz
                                 gentle acceleration                        in the zone                        E-Stop is pressed
```

**E-Stop.** The RViz **E-Stop** panel (top left) publishes `/estop`:
- **STOP**: `estop_gate` blocks every command, sends zero velocity at 10 Hz, and
  cancels the Nav2 goal. New goals do not move the robot while stopped.
- **Resume**: commands pass again; the robot moves only after a new goal.
- The status line shows the state **reported by the robot** (`/estop_state`):
  *STOPPED (confirmed)*, *running*, or *NO ANSWER* (test not running or network down).
- Same from a terminal: `ros2 topic pub --once /estop std_msgs/msg/Bool "{data: true}"` (`false` to resume).

It is a software stop over Wi-Fi, not a replacement for the rover's power switch.

`collision_monitor` (Nav2) **stops the robot. It never steers around anything.**
The stop zone depends on what the robot is being asked to do:

```
   driving forward            driving backward            turning in place / stopped
   ┌──────────────┐ 0.45 m                                    _______
   │   stop zone  │                                         /         \
   │ ┌──────────┐ │           ┌──────────┐                 /  ┌─────┐  \  octagon,
   │ │  robot   │ │           │  robot   │                |   │robot│   | 0.35 m from
   └─┴──────────┴─┘ -0.10 m ┌─┴──────────┴─┐ 0.10 m         \  └─────┘  /  the centre
     ±0.30 m wide           │   stop zone  │                 \_______ /  (corners sweep
                            └──────────────┘ -0.45 m                     a 0.33 m circle)
```

- At least 3 lidar points inside the active zone → output zero velocity.
- A robot stopped facing a wall can still reverse away: only the zone *in the
  direction of motion* counts.
- If the lidar goes silent for 1 s, the data counts as invalid and the robot stops.
- `scan_footprint_filter` first removes lidar hits on the robot itself (antenna,
  NUC, cables) in a 0.54 × 0.52 m box. Otherwise the zone would always contain
  points and the robot would never move.
- On top of this, the **controller** (Regulated Pure Pursuit) slows down near the
  goal, and in test 3 near obstacles.

## 4. Test 1: go to a pose (wheel odometry, no map, no avoidance)

```mermaid
sequenceDiagram
  participant You as You (RViz)
  participant BT as bt_navigator
  participant P as planner (empty costmap)
  participant C as controller (RPP)
  participant S as smoother + safety stop
  You->>BT: 2D Goal Pose (in odom)
  loop every 1 s until arrived
    BT->>P: plan robot → goal
    P-->>BT: straight line (nothing to avoid)
    BT->>C: follow it
  end
  C->>S: turn towards path, drive, slow down, turn to goal heading
  S->>S: pass, or STOP if something is in the zone
  C-->>BT: arrived (≤ 5 cm, ≤ 6°) → SUCCEEDED
  Note over C,BT: no movement for 15 s (e.g. held by safety stop) → ABORTED, no recovery
```

- Costmaps contain **no obstacle layer**, so the planned path is always the direct
  line. The robot has no idea obstacles exist, which is the point of this test.
- Behaviour tree [`test1_goto.xml`](../ros2_ws/src/leo_nav_test/behavior_trees/test1_goto.xml): replan at 1 Hz + follow, nothing else.
- What it proves: the base, controller and wheel odometry can bring the robot to
  a commanded pose. Accuracy = how well the wheels track the real motion.

## 5. Test 2: mapping while it drives

Test 2 = **test 1 unchanged** + **slam_toolbox** in a second terminal. The robot
drives to the goals you click in RViz on wheel odometry only; SLAM builds the map
from the same lidar and odometry but its result is never used for steering.

```mermaid
flowchart LR
  RV["RViz (odom frame)<br/>2D Goal Pose"] -- /goal_pose --> N["test 1 stack<br/>Nav2 + smoother + collision_monitor"] -- cmd_vel --> R["robot"]
  R -- "/scan_filtered + wheel TF" --> ST["slam_toolbox<br/>(online async)"]
  ST -- "/map, TF map→odom" --> RV
  ST -- "save_map.sh" --> F["map.pgm/.yaml<br/>+ pose graph"]
```

- No avoidance: each goal is a straight drive, so you route around obstacles
  with short legs. The safety stop still applies.
- Only one `collision_monitor` may run, so never start another test launch next to it.

- slam_toolbox uses the wheel odometry as its first guess for each scan, then
  scan-matches to correct it. It also closes loops when you come back to a
  known place.
- Parameters are the ones that gave clean maps in the lidar-mount analysis
  (`config/slam_toolbox.yaml`).
- What it proves: the lidar + odometry combination produces a consistent map
  (straight single walls, no doubled edges, correct room size).

## 6. Test 3: SLAM + Nav2 path planning

```mermaid
flowchart LR
  ST["slam_toolbox"] -- "/map" --> GC["global costmap (map frame)<br/>SLAM map + live lidar + inflation"]
  SC["/scan_filtered"] --> GC
  SC --> LC["local costmap (odom frame, 3×3 m)<br/>live lidar + inflation"]
  GC --> PL["planner (NavFn A*)<br/>path AROUND obstacles<br/>unknown space allowed"]
  PL --> BT["bt_navigator<br/>replan 1 Hz"]
  BT --> CT["controller (RPP)<br/>collision check, slows near obstacles"]
  LC --> CT
  CT --> SAFE["smoother + safety stop"] --> M["motors"]
```

- Behaviour tree [`test3_slam_nav.xml`](../ros2_ws/src/leo_nav_test/behavior_trees/test3_slam_nav.xml):
  replan every second (new walls seen by the lidar change the path). If planning or
  following fails: clear costmaps, wait 3 s, and retry (up to 3 times), then ABORTED.
  Spin and BackUp recoveries are deliberately **not** used.
- Goals can be in grey (unexplored) space: the planner is allowed through
  unknown cells, and the path is fixed as the lidar sees more.
- What it proves: the lidar feeds slam_toolbox, Nav2 plans on that live map, and
  the robot reaches goals that are hidden behind obstacles.

## 7. Helper nodes

| Node / script | Where | What it does |
|---|---|---|
| `scan_footprint_filter` | sim + real | `/scan` → `/scan_filtered`, robot self-hits set to "no return" |
| `wheel_odom_tf` | real | TF `odom → base_footprint` from `/wheel_odom`, checks `odom_filter` is off |
| `estop_gate` | all tests | last gate before `/cmd_vel`: blocks commands and cancels the goal while `/estop` is true |
| `nav_test_logger` | tests 1, 3 | one CSV row per goal (result, time, distance, final error; sim: true error and odometry drift), plus the path at 10 Hz |
| `plot_results` | anywhere | PNG of each run's path, optionally over a saved map |
| `rover_odom_tf.sh` | NUC / Pi | switch the rover's gyro odom TF off / on (and persistent variant) |
| `save_map.sh` | where SLAM runs | save occupancy grid + slam_toolbox pose graph |
| `check_nuc.sh` | NUC | pre-flight: packages, lidar, rover visible, odom TF state |

**How the logger gets "true error" in simulation.** Gazebo's real robot pose is put
into the navigation frame by lining it up with the robot's estimated pose at the
moment the logger starts. "True error" is then the distance from the real final
pose to the goal, and "odometry drift" is estimated vs real pose (test 1).
On the real rover these columns stay empty and you fill in `measured_*` with a tape.

## 8. Main settings (where to change them)

| Setting | Value | File |
|---|---|---|
| Max speed | 0.15 m/s, 0.5 rad/s | `config/safety.yaml` (velocity_smoother) + `desired_linear_vel` in nav2 files |
| Goal reached | 5 cm, 0.10 rad (≈6°) | `goal_checker` in `config/nav2_test*.yaml` |
| Give up if stuck | 15 s without 5 cm / 6° of motion | `progress_checker` |
| Robot footprint | 0.48 × 0.46 m | `footprint` in `config/nav2_test*.yaml` (re-measure with NUC + lidar) |
| Self-hit filter box | x ±0.27, y ±0.26 m | parameters of `scan_footprint_filter` |
| Safety stop zones | see section 3 | `config/safety.yaml` |
| Obstacle inflation (test 3) | 0.45 m | `inflation_layer` in `config/nav2_test3_slam.yaml` |
| Lidar mount (real) | x 0.10, y 0, z 0.0435, yaw −90° | `real_base.launch.py` arguments |
| Sim odometry calibration | wheel separation 0.40 m | `sim.launch.py` argument `sim_wheel_separation` |

**Simulation odometry calibration.** A skid-steer robot's wheels slip sideways
when it turns, so it turns less than its wheel speeds suggest. The real firmware
corrects this with `angular_velocity_multiplier: 1.76`. The stock Gazebo model
had no correction and over-counted turns by 11% (a 180° turn gave about 20° of
heading error). `sim.launch.py` uses an effective wheel separation of
0.358 × 1.11 ≈ 0.40 m, which brought the error to about 1% (measured at three
turn rates, 2 Dec 2026).
