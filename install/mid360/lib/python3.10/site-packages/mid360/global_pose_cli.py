import math

import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node


def quaternion_to_yaw(x, y, z, w):
    siny_cosp = 2.0 * (w * z + x * y)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.atan2(siny_cosp, cosy_cosp)


class GlobalPoseCli(Node):
    def __init__(self):
        super().__init__('global_pose_cli')
        self.declare_parameter('pose_topic', '/global_pose')
        self.pose_topic = str(self.get_parameter('pose_topic').value or '/global_pose')
        self.create_subscription(PoseStamped, self.pose_topic, self.pose_callback, 10)

    def pose_callback(self, msg):
        p = msg.pose.position
        q = msg.pose.orientation
        yaw_deg = math.degrees(quaternion_to_yaw(q.x, q.y, q.z, q.w))
        output = (
            f'x={p.x:.3f} y={p.y:.3f} z={p.z:.3f} '
            f'yaw={yaw_deg:.1f}deg stamp={msg.header.stamp.sec}.{msg.header.stamp.nanosec:09d}'
        )
        print(output, flush=True)


def main(args=None):
    rclpy.init(args=args)
    node = GlobalPoseCli()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
