"""Software emergency stop: the last gate before the motors.

    collision_monitor --cmd_vel_safe--> estop_gate --cmd_vel--> robot

/estop (std_msgs/Bool) true  = STOP: drop every command, send zero velocity at
                               10 Hz, and cancel all Nav2 navigate_to_pose goals.
/estop (std_msgs/Bool) false = RESUME: pass commands through again. The robot
                               does not move until you send a new goal.

Publishes /estop_state (std_msgs/Bool, latched, also once per second) so the
RViz "E-Stop" panel can show what the robot really is doing.

Senders: the RViz panel (leo_nav_test_rviz/EStop), or from any terminal
    ros2 topic pub --once /estop std_msgs/msg/Bool "{data: true}"    # stop
    ros2 topic pub --once /estop std_msgs/msg/Bool "{data: false}"   # resume

This is a SOFTWARE stop over Wi-Fi. It does not replace the rover's power
switch: if the network or the NUC fails, the button cannot reach the robot.
If this node itself dies, nothing reaches /cmd_vel any more.
"""

import rclpy
from action_msgs.srv import CancelGoal
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool


class EStopGate(Node):
    def __init__(self):
        super().__init__('estop_gate')
        self.declare_parameter('input_topic', 'cmd_vel_safe')
        self.declare_parameter('output_topic', 'cmd_vel')
        self.declare_parameter('cancel_actions', ['/navigate_to_pose'])

        self.stopped = False
        self.pub = self.create_publisher(Twist, self.get_parameter('output_topic').value, 10)
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(Bool, 'estop_state', latched)
        self.create_subscription(Twist, self.get_parameter('input_topic').value, self.on_cmd, 10)
        # VOLATILE + RELIABLE: accepts the RViz panel and `ros2 topic pub` alike.
        self.create_subscription(Bool, 'estop', self.on_estop,
                                 QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE))
        self.cancel_clients = [
            self.create_client(CancelGoal, a.rstrip('/') + '/_action/cancel_goal')
            for a in self.get_parameter('cancel_actions').value]
        self.create_timer(0.1, self.hold_zero)
        self.create_timer(1.0, self.publish_state)
        self.publish_state()
        self.get_logger().info(
            'E-stop gate ready (RUNNING). Stop: RViz E-Stop panel, or '
            'ros2 topic pub --once /estop std_msgs/msg/Bool "{data: true}"')

    def on_cmd(self, msg: Twist):
        if not self.stopped:
            self.pub.publish(msg)

    def on_estop(self, msg: Bool):
        if msg.data == self.stopped:
            self.publish_state()
            return
        self.stopped = msg.data
        self.pub.publish(Twist())
        if self.stopped:
            self.get_logger().warn('EMERGENCY STOP: commands blocked, cancelling navigation goals')
            for c in self.cancel_clients:
                if c.service_is_ready():
                    c.call_async(CancelGoal.Request())  # zero goal id + zero stamp = cancel all
        else:
            self.get_logger().info('RESUMED: commands pass again (send a new goal to move)')
        self.publish_state()

    def hold_zero(self):
        if self.stopped:
            self.pub.publish(Twist())

    def publish_state(self):
        self.state_pub.publish(Bool(data=self.stopped))


def main():
    rclpy.init()
    node = EStopGate()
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
