#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist

class OdomCmdSafetyBridge(Node):
    def __init__(self):
        super().__init__('odom_cmd_safety_bridge')

        best_effort_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )
        reliable_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10
        )

        # 1. Jembatan /odom (best_effort -> reliable)
        self.odom_sub = self.create_subscription(
            Odometry, '/odom', self.odom_cb, best_effort_qos
        )
        self.odom_pub = self.create_publisher(
            Odometry, '/odom_reliable', reliable_qos
        )

        # 2. Passthrough & Watchdog /cmd_vel_nav -> /cmd_vel (satu arah)
        self.cmd_sub = self.create_subscription(
            Twist, '/cmd_vel_nav', self.cmd_cb, 10
        )
        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel', 10)

        self.last_cmd_time = self.get_clock().now()
        self.is_active = False
        self.watchdog_timer = self.create_timer(0.1, self.watchdog_cb)

    def odom_cb(self, msg: Odometry):
        self.odom_pub.publish(msg)

    def cmd_cb(self, msg: Twist):
        self.cmd_pub.publish(msg)
        self.last_cmd_time = self.get_clock().now()
        self.is_active = (
            abs(msg.linear.x) > 1e-4 or
            abs(msg.linear.y) > 1e-4 or
            abs(msg.angular.z) > 1e-4
        )

    def watchdog_cb(self):
        if not self.is_active:
            return
        elapsed = (self.get_clock().now() - self.last_cmd_time).nanoseconds * 1e-9
        if elapsed > 0.5:
            self.cmd_pub.publish(Twist())
            self.is_active = False
            self.get_logger().warn('Watchdog aktif: /cmd_vel_nav sunyi > 0.5 s, motor dihentikan.')

def main(args=None):
    rclpy.init(args=args)
    node = OdomCmdSafetyBridge()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.cmd_pub.publish(Twist())
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()
