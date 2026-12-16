"""Real rover only: publish TF odom -> base_footprint from /wheel_odom.

On the stock rover this transform comes from LeoOS's odom_filter node, which
takes the heading from the (uncalibrated, biased) IMU gyro. For these tests we
want wheels only, so:
  1. turn odom_filter's TF off   (scripts/rover_odom_tf.sh off)
  2. run this node               (started by real_base.launch.py)

A TF frame can only have one parent publisher, so this node checks every few
seconds that odom_filter really has publish_tf == false and logs an ERROR if
not (two publishers would make the robot pose jump between the two estimates).
"""

import rclpy
from rclpy.executors import ExternalShutdownException
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.srv import GetParameters
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from tf2_ros import TransformBroadcaster


class WheelOdomTf(Node):
    def __init__(self):
        super().__init__('wheel_odom_tf')
        self.declare_parameter('odom_topic', '/wheel_odom')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_footprint')
        self.declare_parameter('odom_filter_node', '/odom_filter')
        self.declare_parameter('check_period', 5.0)

        self.odom_frame = self.get_parameter('odom_frame').value
        self.base_frame = self.get_parameter('base_frame').value
        self.br = TransformBroadcaster(self)
        self.count = 0
        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 self.on_odom, qos_profile_sensor_data)

        filt = self.get_parameter('odom_filter_node').value
        self.param_client = self.create_client(GetParameters, filt + '/get_parameters')
        self.filter_state = None
        self.create_timer(self.get_parameter('check_period').value, self.check)
        self.get_logger().info(
            f'Publishing TF {self.odom_frame} -> {self.base_frame} from '
            f'{self.get_parameter("odom_topic").value} (wheels only)')

    def on_odom(self, msg: Odometry):
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = self.odom_frame
        t.child_frame_id = self.base_frame
        p = msg.pose.pose
        t.transform.translation.x = p.position.x
        t.transform.translation.y = p.position.y
        t.transform.translation.z = 0.0
        t.transform.rotation = p.orientation
        self.br.sendTransform(t)
        self.count += 1

    def check(self):
        if self.count == 0:
            self.get_logger().warn('No wheel odometry received yet - is the rover running?')
        self.count = 0
        if not self.param_client.service_is_ready():
            return  # odom_filter not visible (e.g. other ROS_DOMAIN_ID); nothing to check
        req = GetParameters.Request(names=['publish_tf'])
        self.param_client.call_async(req).add_done_callback(self.on_check)

    def on_check(self, fut):
        try:
            values = fut.result().values
        except Exception:  # noqa: BLE001 - service went away
            return
        if not values:
            return
        publishing = values[0].bool_value
        if publishing:
            self.get_logger().error(
                'odom_filter is ALSO publishing odom -> base_footprint (gyro heading). '
                'Two TF sources = jumping pose. Run: scripts/rover_odom_tf.sh off')
        elif self.filter_state is not False:
            self.get_logger().info('OK: odom_filter TF is off, wheels are the only odom source')
        self.filter_state = publishing


def main():
    rclpy.init()
    node = WheelOdomTf()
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
