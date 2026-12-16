# Test procedure, pass criteria and results

The pass criteria below are **proposals**. Replace them with the numbers from
your own requirement before the real-rover session, and write them down *before*
you run the tests.

## Evidence collected per run

| Evidence | Source | Tests |
|---|---|---|
| Result (SUCCEEDED / ABORTED), time, distance driven | `nav_test_logger` CSV | 1, 3 |
| Error the robot *believes* it has at the goal | CSV `est_err_*` | 1, 3 |
| **Real** final error | sim: CSV `true_err_*` (Gazebo); real: **tape**, written into `measured_err_*` | 1, 3 |
| Odometry drift (estimated vs real pose) | sim: CSV `odom_drift_*` | 1 |
| Safety-stop events | CSV `safety_stops` | 1, 2, 3 |
| Path plot | `plot_results` PNG | 1, 3 |
| Saved map (+ pose graph) | `save_map.sh` | 2, 3 |
| Screen recording of RViz + phone video of the rover | you | all |

## Test 1: go to a pose (wheel odometry, no map, no avoidance)

**Setup:** an open floor area. Start mark plus 5 goal marks taped, each 1–3 m from
its starting point. Include at least one goal behind the start, which needs a
~180° turn.

**Procedure:** robot on the start mark → start `test1_goto` → send goal 1 → when
it finishes, measure → send the next goal from where it stopped (do not reposition).

**Pass (proposal):**
- 5/5 goals SUCCEEDED
- measured final error ≤ 10 cm and ≤ 10° for every goal (the controller stops at
  ≤ 5 cm / 6° by its own estimate; the rest of the budget is odometry drift)
- safety check: one extra run with a box placed on the path → robot stops ≥ 15 cm
  before it and the run ends ABORTED (no contact)

## Test 2: mapping

**Setup:** the test area with a few obstacles **taller than the lidar** (see CONCERNS.md).
Pick one known distance to check, e.g. a wall-to-wall width or a box edge,
and measure it with a tape.

**Procedure:** robot on the start mark → reset odometry → start `test1_goto` plus
slam_toolbox (RUNNING.md) → send short goal legs in RViz through the area
(≥ 10 m in total, including turns, legs ≥ 0.5 m from obstacles) → last goal
(0, 0, 0°) → measure the robot's real offset from the start mark with the tape →
read the SLAM pose `ros2 run tf2_ros tf2_echo map base_footprint` and the odometry
pose `ros2 topic echo --once /wheel_odom` → save the map.

Because the robot drives on wheel odometry, it returns to where the *odometry*
thinks the start is, not exactly to the mark. The check is therefore: does the
SLAM pose agree with the tape better than the odometry does?

**Pass (proposal):**
- walls are single, straight lines (no doubled or smeared edges, no rotated copies)
- known distance in the map (RViz Measure tool) within ±5 cm (= 1 map cell) of the tape
- at the end, SLAM pose within 5 cm / 3° of the tape-measured offset from the start mark
- no contact with obstacles

## Test 3: SLAM + Nav2 path planning

**Setup:** obstacles placed so that each goal is **hidden behind an obstacle**
from where the robot is (the straight line is blocked). Displacement ≤ 3 m per goal.

**Procedure:** robot on the start mark → start `test3_slam_nav` → send 5 goals one
after another → measure each final pose → save the map at the end.

**Pass (proposal):**
- ≥ 5/5 goals SUCCEEDED (4/5 acceptable if the failure is explained and safe)
- measured final error ≤ 10 cm and ≤ 10°
- path driven longer than the straight line for every goal (`path_length_m` >
  `straight_line_m`: it went around)
- no contact with obstacles; safety stops are allowed but recorded

---

## Results sheet (copy per session)

Session: ____ date: ____ floor: ____ battery: ____ V  operator: ____

### Test 1

| Run | Goal (x, y, θ) | Result | Time (s) | Est. error (cm / °) | **Measured error (cm / °)** | Safety stops | Notes |
|---|---|---|---|---|---|---|---|
| 1 | | | | | | | |
| 2 | | | | | | | |
| 3 | | | | | | | |
| 4 | | | | | | | |
| 5 | | | | | | | |
| safety | box on path | | | | stop distance: ___ cm | | |

### Test 2

| Check | Value | Pass? |
|---|---|---|
| Total distance driven (m) | | |
| Doubled / smeared walls? | | |
| Known distance: tape vs map (cm) | ___ vs ___ | |
| Real offset from start mark, tape (cm / °) | | |
| SLAM pose at the end (cm / °) | | |
| Odometry pose at the end (cm / °) | | |
| Map file | | |

### Test 3

| Run | Goal (x, y, θ) | Obstacle in the way | Result | Time (s) | Driven / straight (m) | **Measured error (cm / °)** | Safety stops | Notes |
|---|---|---|---|---|---|---|---|---|
| 1 | | | | | | | | |
| 2 | | | | | | | | |
| 3 | | | | | | | | |
| 4 | | | | | | | | |
| 5 | | | | | | | | |

---

## Simulation results (2 Dec 2026, Gazebo `leo_room`)

Run headless on the laptop with the files in this package, before any real-rover
session. The raw CSVs and maps are in [`sim_results/`](sim_results/).

### Test 1: 3/3 goals reached, safety stop demonstrated

| Run | Goal (x, y, θ) | Result | Time | Driven | Est. error | **True error** | Odom drift | Safety stops |
|---|---|---|---|---|---|---|---|---|
| 1 | (1.5, −0.5, 0°) | SUCCEEDED | 14.5 s | 1.55 m | 4.3 cm / 2.6° | **4.4 cm / 2.7°** | 0.0 cm / 0.1° | 0 |
| 2 | (2.5, −0.3, 0°) | SUCCEEDED | 10.7 s | 1.02 m | 3.9 cm / 4.0° | **4.1 cm / 4.0°** | 0.3 cm / 0.0° | 0 |
| 3 | (0, 0, 180°) | SUCCEEDED | 27.6 s | 2.47 m | 4.2 cm / 5.3° | **7.4 cm / 4.3°** | 4.4 cm / 0.9° | 0 |
| 4 | (2.0, 0.5, 90°), 25 cm from box_1 | ABORTED (by design) | 39.9 s | 1.75 m | n/a | n/a | 4.5 cm / 0.1° | 3 |

Run 4 is the safety demonstration. Turning to the goal heading would have swept
the robot's corners into box_1, so the safety stop held it. With no avoidance
allowed, it gave up after 15 s without moving.

![Test 1 paths](img/sim_test1_paths.png)

Solid = where the robot thought it was, dashed = where it really was. Run 3 shows
the wheel-odometry drift building up over a 2.5 m return with two turns on the spot.

### Test 2: 5/5 goals on wheel odometry, clean map (test 1 + SLAM)

Run 3 Dec 2026 with `test1_goto` + slam_toolbox on a fresh Gazebo start: a loop
of five goals sent in the `odom` frame, about 6 m driven, ending back at (0, 0, 0°).

| Run | Goal (x, y, θ) | Result | Time | Driven | **True error** | Odom drift |
|---|---|---|---|---|---|---|
| 1 | (1.0, 0, 0°) | SUCCEEDED | 8.8 s | 0.95 m | 4.8 cm / 0.0° | 0.0 cm / 0.0° |
| 2 | (1.0, −0.8, −90°) | SUCCEEDED | 10.9 s | 0.76 m | 4.8 cm / 5.9° | 0.3 cm / 0.6° |
| 3 | (−0.8, −0.8, 180°) | SUCCEEDED | 17.6 s | 1.76 m | 5.6 cm / 0.9° | 3.3 cm / 1.2° |
| 4 | (−0.8, 0.8, 90°) | SUCCEEDED | 16.4 s | 1.56 m | 4.5 cm / 1.5° | 5.2 cm / 1.7° |
| 5 | (0, 0, 0°) | SUCCEEDED | 17.2 s | 1.07 m | 4.2 cm / 5.7° | 1.0 cm / 2.3° |

End-of-loop check: true position (−2.0, 3.6) cm, SLAM position (`map → base_footprint`)
(−1.2, 4.6) cm, i.e. SLAM within 1.3 cm of the truth.

![Test 2 paths on the SLAM map](img/sim_test2_rviz_paths.png)

Walls are single straight lines and all four obstacles are in the right places.
Files: `sim_results/test2_rviz_20261203_102622*.csv`, `sim_results/sim_test2_rviz.*`
(the logger names the CSV `test1_goto_*` because test 2 runs the test 1 launch).

#### Earlier teleop version (replaced)

Scripted teleop drive (about 4 m with four 90° turns), then a long straight
drive into the west wall. The safety stop held the robot with its centre 0.48 m
from the wall (bumper about 24 cm away) for the remaining ~21 s, while teleop
kept commanding forward.

![Test 2 map](img/sim_test2_map.png)

Walls are single straight lines and the obstacles are in the right places. The
map is tilted about 3° because it starts aligned with the odometry frame, which had
drifted during the earlier test 1 runs in the same Gazebo session. A fresh start
gives an aligned map.

### Test 3: 3/3 goals behind obstacles reached

| Run | Goal (x, y, θ) | In the way | Result | Time | Driven (straight line) | Est. error | **True error** | Safety stops |
|---|---|---|---|---|---|---|---|---|
| 1 | (2.65, 1.32, 0°) | box_1 | SUCCEEDED | 35.8 s | 3.66 m (2.96 m) | 4.1 cm / 4.1° | **3.3 cm / 3.5°** | 0 |
| 2 | (0, 0, 180°) | box_1 | SUCCEEDED | 32.9 s | 3.68 m (2.96 m) | 4.1 cm / 2.4° | **3.9 cm / 2.4°** | 0 |
| 3 | (2.1, −2.1, −90°) | pillar_1 | SUCCEEDED | 37.3 s | 3.48 m (2.97 m) | 4.3 cm / 5.5° | **2.9 cm / 5.1°** | 0 |

![Test 3 paths on the SLAM map](img/sim_test3_paths.png)

### Real-rover pipeline dry run (recorded data)

The real-rover chain (`real_base.launch.py lidar:=false`, then `wheel_odom_tf`,
the −90° lidar fix, `scan_footprint_filter`, and slam_toolbox with `config/slam_toolbox.yaml`) was
run on the laptop against the 25 Nov bag `top_nuc_straight` (real `/scan` and
`/wheel_odom`). It produced a sharp, single-walled map of the lab:

![Real data map](img/real_bag_dryrun_map.png)

**Not yet tested on the real rover:** Nav2 driving (tests 1 and 3), the safety
stop with the real lidar, the `odom_filter` switch against the real LeoOS, and
anything involving the real floor's grip.
