import rclpy
from rclpy.node import Node 
from geometry_msgs.msg import PoseStamped
import numpy


class EchoPoseNode(Node):
    def __init__(self):
        super().__init__("echo_pose")

        self.sub = self.create_subscription(
            PoseStamped,
            "target_pose",
            self.callback,
            10
        )

        self.pub = self.create_publisher(
            PoseStamped,
            "target_pose",
            8,
        )

    def callback(self, msg: PoseStamped):
        p = msg.pose.position
        self.get_logger().info(
            f"target_pose: x={p.x:.3f} y={p.y:.3f} z={p.z:.3f}"
        )

def main(args=None):
    rclpy.init(args=args)

    node = EchoPoseNode()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass

    node.destroy_node()
    rclpy.shutdown()

if __name__ == "__main__":
    main()
