# Concerns, limits and things to check

Most important first. The first section is about safety; the second is about
whether the results really prove what you want them to.

## Safety

1. **The lidar only sees one horizontal slice.** On top of the NUC it scans at
   roughly 0.25–0.30 m above the floor (re-measure). Anything lower (low boxes,
   cables, steps, a chair base) or anything overhanging (a table top at NUC
   height) is invisible to SLAM, to the planner **and to the safety stop**.
   Use obstacles **taller than the lidar** in the test area and keep tables away.

2. **The safety stop is software on the NUC.** If the NUC, Wi-Fi or a node dies
   mid-motion, nothing in this package stops the motors. I did **not** verify
   what the Leo firmware does when `/cmd_vel` stops arriving. Test it once with
   the wheels off the ground (drive, then Ctrl-C the test launch). Until then,
   keep someone next to the rover who can lift it or switch it off. The low
   speeds (0.15 m/s, 0.5 rad/s) limit the damage. The RViz **E-Stop** button
   has the same weakness: it travels laptop → Wi-Fi → NUC, so if the network is
   down the button does nothing. Treat it as a convenience stop; the power
   switch is the real one.

3. **Anything publishing directly on `/cmd_vel` bypasses the safety stop.**
   To drive by hand while a test is running (no goal active), remap teleop onto
   Nav2's output so it passes the speed limit and the safety stop:
   `ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -r cmd_vel:=cmd_vel_nav -p speed:=0.15 -p turn:=0.5`.
   If you drive a stuck robot out by hand on `/cmd_vel`, you are the safety system.
   The rover's own `heading_controller` (LeoOS, on the Pi) also publishes on
   `/cmd_vel`, but only while something sends to `/heading_controller/cmd_vel`
   (checked 9 Dec: silent when idle). Don't drive with the Leo web UI or any
   other rover-side teleop during a test: those commands skip the safety stop
   and mix with Nav2's.

4. **What the lidar misses:** glass, mirrors, shiny metal, matte black surfaces,
   and thin chair or table legs can return no points or wrong ones. Avoid them in
   the test area, or accept and note it.

5. **Blind band around the body.** `scan_footprint_filter` deletes every lidar
   point within x ±0.27, y ±0.26 m of the robot centre, because those are hits
   on the robot itself. Something already touching the robot is not seen. The
   stop zones reach further than this box (0.45 m ahead/behind, 0.35 m when
   turning), so an obstacle is normally caught before it gets that close.

6. **Robot "stuck" by the safety stop.** When an obstacle is within about 0.35 m,
   the robot cannot turn in place (turning zone). In test 1 it then aborts after
   15 s (by design, no avoidance). In test 3 it clears costmaps, waits and
   retries 3 times, then aborts. Move the obstacle or move the robot by hand.

7. **Footprint.** The 0.48 × 0.46 m box is the bare Leo. Measure the rover with
   the NUC and lidar mounted; if anything sticks out, enlarge the footprint
   (both nav2 files) and the filter box, or the planner will cut corners.

## Validity of the evidence

8. **Only the tape measurement proves accuracy on the real rover.** The CSV's
   `est_err_*` is the error the robot *believes* it has, and it is almost always
   under the 5 cm goal tolerance by construction. Real error = estimate error +
   odometry drift (test 1) or SLAM error (test 3). Report `measured_err_*`.

9. **Wheel odometry is good in straight lines and weaker in turns.** The Leo is
   skid-steer: the wheels slip sideways when it turns. The firmware corrects
   this with `angular_velocity_multiplier: 1.76`, tuned by the manufacturer, but
   the right value depends on the floor. Expect test 1 to be less accurate on
   goals that need large turns. Quick check before the session: put the rover on
   a taped heading line, turn it 360° in place with teleop, and compare the
   real heading with `/wheel_odom`. Record the result; don't change the firmware
   for this test.

10. **The start pose defines the coordinates, but only after an odometry reset.**
    On the real rover `/wheel_odom` counts from when the rover booted (on 2 Dec it
    read x = 3.0, y = 1.0 at rest). `odom` is that origin, and slam_toolbox's `map`
    starts aligned with `odom`. So: rover on the start mark, then
    `ros2 service call /reset_odometry std_srvs/srv/Trigger`, then launch the test.
    Moving the robot by hand afterwards breaks the link between RViz coordinates
    and your tape marks (reset and restart the launch). In simulation odom starts
    at the spawn pose, so no reset is needed there.

11. **The rover's gyro odom TF comes back after every rover restart.**
    `rover_odom_tf.sh off` is not permanent (unless you use `persist-off`).
    `check_nuc.sh` and `wheel_odom_tf` both flag it; don't ignore the ERROR,
    because two odometry sources make the robot's pose jump.

12. **Lidar orientation.** The −90° yaw comes from the mount analysis. Check it
    once in RViz (stand in front of the rover → points must be in front). A wrong
    yaw gives a rotated map and a safety stop facing the wrong way.

13. **Goal tolerance 5 cm / 6° may be tight for the real floor.** If the rover
    creeps back and forth or keeps turning at the goal, relax it to
    0.10 / 0.15 in `goal_checker` and write that down with the results.

14. **Time sync between the Pi and the NUC.** `/wheel_odom` is stamped by the
    Pi and `/scan` by the NUC. On 25 Nov the delay was 3–9 ms (both on NTP).
    If NTP is lost you will see TF "extrapolation" errors. Check with
    `ros2 topic delay /wheel_odom` on the NUC.

15. **Wi-Fi load.** RViz on the laptop receives the map and costmaps over Wi-Fi.
    If RViz lags, untick the costmap displays. Navigation itself runs on the NUC
    and is not affected by RViz lag.

## Simulation vs real

16. **What simulation proves, and what it doesn't.** The simulation runs show the
    software is wired correctly: frames, Nav2 settings, behaviour trees, safety
    stop logic, SLAM settings, logging. They do not prove the hardware will
    behave the same. Known differences:
    - Simulated lidar: perfect 360°, 1 cm noise, no reflections. Real: 354° usable, real noise.
    - Simulated lidar sits at x = 0, 0.20 m up (stock "top" mount); real is
      x = 0.10 m on the NUC with the −90° yaw.
    - Floor grip differs, so turning slip differs. The simulation is calibrated
      with an effective wheel separation of 0.40 m; the real firmware uses its own 1.76 multiplier.
    - Neither uses the IMU.

17. **The world is small and tidy.** `leo_room` is an 8 × 8 m room with four
    obstacles. A real room has clutter, people and featureless stretches (long
    plain walls) where scan matching is weaker.
