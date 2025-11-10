import rclpy
from rclpy.node import Node 
from std_msgs.msg import Float64MultiArray
from enum import Enum
from std_srvs.srv import Trigger
from typing import List
import serial


class SlaveCommand(Enum):
    # commands from master
    PING = 0x01
    STOP = 0x0A
    TARGET_ANGLES = 0x02
    CONTROLMODE = 0x04
    TARGET_VEL = 0x03
    CONFIGURE = 0x07

    #commands from slave
    CURRENT_ANGLES = 0x08
    CURRENT_VELS = 0x09
    PANIC = 0x06

class ParsePacket:
    def __init__(self):
        self.current_command: SlaveCommand | None = None
        self.current_payload = None

    def parse(self, command: bytearray):
        # [start byte][command_id][payload_len][payload][CRC16]
        if command[0] != 0xAA:
            return "invalid start"
        
        if not self.check_crc(command):
            return "invalid crc"
        
        for cmd in SlaveCommand:
            if command[1] == cmd:
                self.current_command = cmd

        if not self.current_command:
            return "no valid command found"

        for i in range(command[2]):
            self.current_payload = command[3 + i]

        if not self.current_payload:
            return "no payload encountered"
        
    
    def check_crc(self, comman: bytearray):
        #TODO: implement CRC logic
        pass



class EchoPoseNode(Node):
    def __init__(self):
        super().__init__("echo_pose")

        self.sub = self.create_subscription(
            Float64MultiArray,
            "/arm/target_angles",
            self.joint_command_callback,
            10
        )

        self.pub = self.create_publisher(
            Float64MultiArray,
            "/arm/joint/states",
            10,
        )

        self.homing_service = self.create_service(

        )


        
    def joint_command_callback(self, msg):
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
