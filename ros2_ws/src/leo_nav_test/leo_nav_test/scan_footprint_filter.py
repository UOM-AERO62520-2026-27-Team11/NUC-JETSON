"""Remove lidar hits on the robot itself.

Subscribes to /scan, publishes /scan_filtered with every beam that lands
inside a box around the robot (in base_footprint) set to +inf ("no return").

Why: the safety stop zone and the costmaps cover the robot body. A lidar hit
on the antenna, the NUC or a cable would otherwise look like an obstacle
touching the robot, and the safety stop would never let it move.

The box is in base_footprint (x forward, y left). The laser -> base_footprint
transform is looked up once (it is static), so the lidar yaw fix on the real
rover (laser 0 deg pointing right) is handled automatically.
"""

import math

import numpy as np
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformException, TransformListener


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ScanFootprintFilter(Node):
    def __init__(self):
        super().__init__('scan_footprint_filter')
        self.declare_parameter('input_topic', '/scan')
        self.declare_parameter('output_topic', '/scan_filtered')
        self.declare_parameter('base_frame', 'base_footprint')
        # Box (m, base_footprint) whose hits are removed. Slightly bigger than the robot.
        self.declare_parameter('box_x_min', -0.27)
        self.declare_parameter('box_x_max', 0.27)
        self.declare_parameter('box_y_min', -0.26)
        self.declare_parameter('box_y_max', 0.26)

        self.base_frame = self.get_parameter('base_frame').value
        self.box = [self.get_parameter(n).value
                    for n in ('box_x_min', 'box_x_max', 'box_y_min', 'box_y_max')]

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.laser_pose = None    # (x, y, yaw) of the laser in base_frame
        self.cache_key = None     # (n_beams, angle_min, angle_increment)
        self.cos_sin = None
        self.removed_last = 0

        out_qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE)
        self.pub = self.create_publisher(
            LaserScan, self.get_parameter('output_topic').value, out_qos)
        self.sub = self.create_subscription(
            LaserScan, self.get_parameter('input_topic').value, self.on_scan,
            qos_profile_sensor_data)
        self.create_timer(10.0, self.report)
        self.get_logger().info(
            f'Removing hits inside x[{self.box[0]}, {self.box[1]}] '
            f'y[{self.box[2]}, {self.box[3]}] m of {self.base_frame}')

    def report(self):
        if self.laser_pose is None:
            self.get_logger().warn(
                f'No transform {self.base_frame} <- laser yet: /scan_filtered is NOT published')
        else:
            self.get_logger().debug(f'{self.removed_last} self-hits removed in the last scan')

    def on_scan(self, msg: LaserScan):
        if self.laser_pose is None:
            try:
                t = self.tf_buffer.lookup_transform(
                    self.base_frame, msg.header.frame_id, Time())
            except TransformException:
                return  # warned by report()
            tr = t.transform.translation
            self.laser_pose = (tr.x, tr.y, yaw_from_quat(t.transform.rotation))
            self.get_logger().info(
                'Laser in %s: x=%.3f y=%.3f yaw=%.1f deg' % (
                    self.base_frame, tr.x, tr.y, math.degrees(self.laser_pose[2])))

        n = len(msg.ranges)
        key = (n, msg.angle_min, msg.angle_increment)
        if key != self.cache_key:
            lx, ly, lyaw = self.laser_pose
            ang = msg.angle_min + np.arange(n) * msg.angle_increment + lyaw
            self.cos_sin = (np.cos(ang), np.sin(ang))
            self.cache_key = key

        r = np.asarray(msg.ranges, dtype=np.float32)
        lx, ly, _ = self.laser_pose
        with np.errstate(invalid='ignore'):
            px = lx + r * self.cos_sin[0]
            py = ly + r * self.cos_sin[1]
            inside = ((px > self.box[0]) & (px < self.box[1]) &
                      (py > self.box[2]) & (py < self.box[3]) & np.isfinite(r))
        self.removed_last = int(inside.sum())
        r[inside] = np.inf
        msg.ranges = r.tolist()
        if len(msg.intensities) == n:
            inten = np.asarray(msg.intensities, dtype=np.float32)
            inten[inside] = 0.0
            msg.intensities = inten.tolist()
        self.pub.publish(msg)


def main():
    rclpy.init()
    node = ScanFootprintFilter()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.destroy_node()
            rclpy.try_shutdown()


if __name__ == '__main__':
    main()
