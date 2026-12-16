"""Record one CSV row per navigation goal, as evidence for tests 1 and 3.

How it works
  * /goal_pose (RViz "2D Goal Pose" tool)            -> the target
  * /navigate_to_pose/_action/status                 -> when a goal starts / ends
  * TF  <global_frame> -> base_footprint              -> where the robot THINKS it is
  * /collision_monitor_state                         -> safety-stop events
  * sim only: /sim/ground_truth (Odometry, Gazebo)   -> where the robot REALLY is

For each finished goal it writes: result, time, distance driven, the
estimated final error, and (sim) the true final error and odometry drift.
On the real rover the "true" columns are empty: fill measured_* by tape.

Ground truth (sim) is put into the same frame as the goal by lining it up
with the robot's estimated pose at the moment the logger starts. So "true
error" and "odom drift" count from logger start: start the test launch with
the robot standing still, before you drive.
"""

import csv
import math
import os
from datetime import datetime

import rclpy
from rclpy.executors import ExternalShutdownException
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from nav2_msgs.msg import CollisionMonitorState
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from tf2_ros import Buffer, TransformException, TransformListener

TERMINAL = {GoalStatus.STATUS_SUCCEEDED: 'SUCCEEDED',
            GoalStatus.STATUS_CANCELED: 'CANCELED',
            GoalStatus.STATUS_ABORTED: 'ABORTED'}

COLUMNS = ['run', 'test', 'stamp', 'result', 'duration_s', 'path_length_m',
           'start_x', 'start_y', 'goal_x', 'goal_y', 'goal_yaw_deg', 'straight_line_m',
           'est_x', 'est_y', 'est_yaw_deg', 'est_err_xy_cm', 'est_err_yaw_deg',
           'true_x', 'true_y', 'true_yaw_deg', 'true_err_xy_cm', 'true_err_yaw_deg',
           'odom_drift_cm', 'odom_drift_deg', 'safety_stops',
           'measured_err_xy_cm', 'measured_err_yaw_deg', 'notes']


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def compose(a, b):
    """b (expressed in frame a) expressed in a's parent frame."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return (a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], wrap(a[2] + b[2]))


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return (-c * a[0] - s * a[1], s * a[0] - c * a[1], wrap(-a[2]))


def compose_inv(origin, pose):
    """pose expressed in the frame of origin (both (x, y, yaw) in the same frame)."""
    dx, dy = pose[0] - origin[0], pose[1] - origin[1]
    c, s = math.cos(origin[2]), math.sin(origin[2])
    return (c * dx + s * dy, -s * dx + c * dy, wrap(pose[2] - origin[2]))


def r(v, nd=3):
    return '' if v is None else round(v, nd)


class NavTestLogger(Node):
    def __init__(self):
        super().__init__('nav_test_logger')
        self.declare_parameter('test_name', 'test')
        self.declare_parameter('global_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('output_dir', '~/leo_nav_test_results')
        self.declare_parameter('truth_topic', '')        # sim: /sim/ground_truth

        self.test = self.get_parameter('test_name').value
        self.gframe = self.get_parameter('global_frame').value
        self.bframe = self.get_parameter('base_frame').value

        out_dir = os.path.expanduser(self.get_parameter('output_dir').value)
        os.makedirs(out_dir, exist_ok=True)
        stamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        self.csv_path = os.path.join(out_dir, f'{self.test}_{stamp}.csv')
        with open(self.csv_path, 'w', newline='') as f:
            csv.writer(f).writerow(COLUMNS)
        # Robot path during each goal (10 Hz), for plot_results.py.
        self.traj_path = self.csv_path.replace('.csv', '_traj.csv')
        with open(self.traj_path, 'w', newline='') as f:
            csv.writer(f).writerow(['run', 't', 'est_x', 'est_y', 'est_yaw', 'true_x', 'true_y',
                                    'goal_x', 'goal_y', 'goal_yaw'])

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.pending_goal = None       # (x, y, yaw) in gframe, from /goal_pose, not yet matched to a run
        self.goals = {}                # goal uuid -> record dict
        self.done = set()
        self.run = 0
        self.truth_origin = None
        self.truth_now = None          # (x, y, yaw) relative to truth_origin
        self.stop_events = 0
        self.last_cm_action = 0

        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        status_qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                                durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                 self.on_status, status_qos)
        self.create_subscription(CollisionMonitorState, '/collision_monitor_state',
                                 self.on_cm_state, 10)
        truth_topic = self.get_parameter('truth_topic').value
        if truth_topic:
            self.create_subscription(Odometry, truth_topic, self.on_truth, 10)
        self.create_timer(0.1, self.sample)

        self.get_logger().info(
            f'Logging {self.test} goals (frame {self.gframe}) to {self.csv_path}. '
            'Send goals with the RViz "2D Goal Pose" tool.')

    # ---------------------------------------------------------------- inputs
    def robot_pose(self):
        try:
            t = self.tf_buffer.lookup_transform(self.gframe, self.bframe, Time())
        except TransformException:
            return None
        tr = t.transform.translation
        return (tr.x, tr.y, yaw_of(t.transform.rotation))

    def on_goal(self, msg: PoseStamped):
        p = (msg.pose.position.x, msg.pose.position.y, yaw_of(msg.pose.orientation))
        if msg.header.frame_id and msg.header.frame_id != self.gframe:
            try:
                t = self.tf_buffer.lookup_transform(self.gframe, msg.header.frame_id, Time())
                o = (t.transform.translation.x, t.transform.translation.y,
                     yaw_of(t.transform.rotation))
                c, s = math.cos(o[2]), math.sin(o[2])
                p = (o[0] + c * p[0] - s * p[1], o[1] + s * p[0] + c * p[1], wrap(o[2] + p[2]))
            except TransformException:
                self.get_logger().warn(f'Goal in {msg.header.frame_id}, cannot convert to {self.gframe}')
        # /goal_pose and the action status can arrive in either order:
        # give the goal to a run that started without one, or keep it for the next run.
        waiting = [rec for rec in self.goals.values() if rec['goal'] is None]
        if waiting:
            waiting[-1]['goal'] = p
            self.announce(waiting[-1])
        else:
            self.pending_goal = p

    def on_truth(self, msg: Odometry):
        p = msg.pose.pose
        world_base = (p.position.x, p.position.y, yaw_of(p.orientation))
        if self.truth_origin is None:
            est = self.robot_pose()
            if est is None:
                return  # wait until the navigation frame exists
            # Where the navigation frame (odom / map) sits in the Gazebo world.
            self.truth_origin = compose(world_base, inverse(est))
            self.get_logger().info(
                'Ground truth aligned: %s origin is at world x=%.3f y=%.3f yaw=%.1f deg' % (
                    self.gframe, self.truth_origin[0], self.truth_origin[1],
                    math.degrees(self.truth_origin[2])))
        self.truth_now = compose_inv(self.truth_origin, world_base)

    def on_cm_state(self, msg: CollisionMonitorState):
        if msg.action_type == CollisionMonitorState.STOP and self.last_cm_action != msg.action_type:
            self.stop_events += 1
            self.get_logger().warn(f'SAFETY STOP ({msg.polygon_name})')
        self.last_cm_action = msg.action_type

    def on_status(self, msg: GoalStatusArray):
        for st in msg.status_list:
            gid = bytes(st.goal_info.goal_id.uuid)
            if gid in self.done:
                continue
            if gid not in self.goals and st.status in (GoalStatus.STATUS_ACCEPTED,
                                                       GoalStatus.STATUS_EXECUTING):
                self.start_goal(gid)
            if st.status in TERMINAL and gid in self.goals:
                self.finish_goal(gid, TERMINAL[st.status])

    # ---------------------------------------------------------------- per goal
    def start_goal(self, gid):
        self.run += 1
        pose = self.robot_pose()
        rec = {'run': self.run, 't0': self.get_clock().now(), 'goal': self.pending_goal,
               'start': pose, 'last': pose, 'length': 0.0, 'stops0': self.stop_events}
        self.pending_goal = None
        self.goals[gid] = rec
        if rec['goal'] is not None:
            self.announce(rec)

    def announce(self, rec):
        g = rec['goal']
        self.get_logger().info('Run %d: goal (%.2f, %.2f, %.0f deg)' % (
            rec['run'], g[0], g[1], math.degrees(g[2])))

    def sample(self):
        if not self.goals:
            return
        pose = self.robot_pose()
        if pose is None:
            return
        t = self.get_clock().now()
        true = self.truth_now
        with open(self.traj_path, 'a', newline='') as f:
            w = csv.writer(f)
            for rec in self.goals.values():
                if rec['last'] is not None:
                    rec['length'] += math.hypot(pose[0] - rec['last'][0], pose[1] - rec['last'][1])
                rec['last'] = pose
                g = rec['goal']
                w.writerow([rec['run'], r((t - rec['t0']).nanoseconds * 1e-9, 2),
                            r(pose[0]), r(pose[1]), r(pose[2]),
                            r(true and true[0]), r(true and true[1]),
                            r(g and g[0]), r(g and g[1]), r(g and g[2])])

    def finish_goal(self, gid, result):
        rec = self.goals.pop(gid)
        self.done.add(gid)
        dur = (self.get_clock().now() - rec['t0']).nanoseconds * 1e-9
        if rec['goal'] is None:
            self.get_logger().warn(
                f'Run {rec["run"]}: goal pose unknown (sent without /goal_pose, e.g. from the '
                'Nav2 panel?) - errors left empty. Use the "2D Goal Pose" tool.')
        est = self.robot_pose()
        goal, start, true = rec['goal'], rec['start'], self.truth_now

        def err(p):
            if p is None or goal is None:
                return None, None
            return (100 * math.hypot(p[0] - goal[0], p[1] - goal[1]),
                    math.degrees(abs(wrap(p[2] - goal[2]))))

        est_xy, est_yaw = err(est)
        true_xy, true_yaw = err(true)
        drift_cm = drift_deg = None
        if est is not None and true is not None and self.gframe == 'odom':
            drift_cm = 100 * math.hypot(est[0] - true[0], est[1] - true[1])
            drift_deg = math.degrees(abs(wrap(est[2] - true[2])))
        line = None
        if goal is not None and start is not None:
            line = math.hypot(goal[0] - start[0], goal[1] - start[1])

        row = [rec['run'], self.test, datetime.now().isoformat(timespec='seconds'), result,
               r(dur, 1), r(rec['length'], 2),
               r(start and start[0]), r(start and start[1]),
               r(goal and goal[0]), r(goal and goal[1]), r(goal and math.degrees(goal[2]), 1),
               r(line, 2),
               r(est and est[0]), r(est and est[1]), r(est and math.degrees(est[2]), 1),
               r(est_xy, 1), r(est_yaw, 1),
               r(true and true[0]), r(true and true[1]), r(true and math.degrees(true[2]), 1),
               r(true_xy, 1), r(true_yaw, 1), r(drift_cm, 1), r(drift_deg, 1),
               self.stop_events - rec['stops0'], '', '', '']
        with open(self.csv_path, 'a', newline='') as f:
            csv.writer(f).writerow(row)

        msg = f'Run {rec["run"]}: {result} in {dur:.1f} s, drove {rec["length"]:.2f} m'
        if est_xy is not None:
            msg += f' | estimated error {est_xy:.1f} cm / {est_yaw:.1f} deg'
        if true_xy is not None:
            msg += f' | TRUE error {true_xy:.1f} cm / {true_yaw:.1f} deg'
        if drift_cm is not None:
            msg += f' | odom drift {drift_cm:.1f} cm / {drift_deg:.1f} deg'
        (self.get_logger().info if result == 'SUCCEEDED' else self.get_logger().warn)(msg)


def main():
    rclpy.init()
    node = NavTestLogger()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        print(f'[nav_test_logger] Results: {node.csv_path} (+ _traj.csv)', flush=True)
        if rclpy.ok():
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
