import rclpy
from rclpy.node import Node 
from geometry_msgs.msg import PoseStamped

class TargetAnglesPublisher(Node):
    def __init__(self):
        super().__init__("angles_publisher")

        self.pub = self.create_publisher(
            PoseStamped,
            "target_angles",
            10,
        )



    