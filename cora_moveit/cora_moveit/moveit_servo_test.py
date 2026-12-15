#!/usr/bin/env python3
"""
Keyboard teleop node for MoveIt Servo (Python version)
"""
from ament_index_python.packages import get_package_share_directory
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import TwistStamped
from control_msgs.msg import JointJog
from moveit_msgs.srv import ServoCommandType
import sys
import termios
import tty
import signal
from cora_robot_info import load_robot_layout

# Key mappings
KEYCODE_UP = "\x41"
KEYCODE_DOWN = "\x42"
KEYCODE_RIGHT = "\x43"
KEYCODE_LEFT = "\x44"
KEYCODE_PERIOD = "."
KEYCODE_SEMICOLON = ";"
KEYCODE_Q = "Q"
KEYCODE_R = "r"
KEYCODE_J = "j"
KEYCODE_T = "t"
KEYCODE_W = "w"
KEYCODE_E = "e"


# TODO: #1 read self.base_frame/self.command_frame from robot_layout.yaml
# (base_frame / self.command_frame) rather than module-level constants.


class KeyboardServo(Node):
    def __init__(self):
        super().__init__("servo_keyboard_input")
        self.twist_pub = self.create_publisher(
            TwistStamped, "/servo_node/delta_twist_cmds", 10
        )
        self.joint_pub = self.create_publisher(
            JointJog, "/servo_node/delta_joint_cmds", 10
        )
        self.switch_input_client = self.create_client(
            ServoCommandType, "servo_node/switch_command_type"
        )

        robot_layout = load_robot_layout()

        self.joint_vel_cmd = 1.0
        arm = robot_layout.arm
        self.command_frame = arm.tip
        self.base_frame = arm.base
        self.ee_frame = robot_layout.frames.end_effector

        # TODO: #1 derive joint names from the generated robot_layout.yaml
        # (arm_joints) — see C-O-R-A/configurator#2 for the contract.
        self.joint_names = arm.joints

        self.get_logger().info("Keyboard Servo Node started. Press 'Q' to quit.")
        self.get_logger().info("Controls:")
        self.get_logger().info("  Up/Down: Move X +/-")
        self.get_logger().info("  Left/Right: Move Y +/-")
        self.get_logger().info("  . / ;: Move Z +/-")
        self.get_logger().info("  1-N: Jog joint N")
        self.get_logger().info("  R: Reverse joint direction")
        self.get_logger().info("  J: Switch to joint jog")
        self.get_logger().info("  T: Switch to twist")
        self.get_logger().info("  W: Use base frame")
        self.get_logger().info("  E: Use end-effector frame")
        self.get_logger().info("  Q: Quit")

    def run(self):
        old_settings = termios.tcgetattr(sys.stdin)
        tty.setcbreak(sys.stdin.fileno())
        try:
            while True:
                c = sys.stdin.read(1)
                if not c:
                    continue
                if self.handle_key(c):
                    break
        finally:
            termios.tcsetattr(sys.stdin, termios.TCSADRAIN, old_settings)

    def handle_key(self, c):
        publish_twist = False
        publish_joint = False

        twist_msg = TwistStamped()
        joint_msg = JointJog()
        joint_msg.joint_names = self.joint_names
        joint_msg.velocities = [0.0] * len(self.joint_names)

        # Cartesian commands
        if c == KEYCODE_UP:
            twist_msg.twist.linear.x = 0.5
            publish_twist = True
        elif c == KEYCODE_DOWN:
            twist_msg.twist.linear.x = -0.5
            publish_twist = True
        elif c == KEYCODE_LEFT:
            twist_msg.twist.linear.y = -0.5
            publish_twist = True
        elif c == KEYCODE_RIGHT:
            twist_msg.twist.linear.y = 0.5
            publish_twist = True
        elif c == KEYCODE_PERIOD:
            twist_msg.twist.linear.z = -0.5
            publish_twist = True
        elif c == KEYCODE_SEMICOLON:
            twist_msg.twist.linear.z = 0.5
            publish_twist = True

        # Joint commands
        elif c.isdigit() and 1 <= int(c) <= len(self.joint_names):
            joint_index = int(c) - 1
            joint_msg.velocities[joint_index] = self.joint_vel_cmd
            publish_joint = True
        elif c == KEYCODE_R:
            self.joint_vel_cmd *= -1

        # Switch input type
        elif c == KEYCODE_J:
            self.switch_command_type("JOINT_JOG")
        elif c == KEYCODE_T:
            self.switch_command_type("TWIST")

        # Switch command frame
        elif c == KEYCODE_W:
            self.command_frame = self.base_frame
            self.get_logger().info(
                f"Command frame set to {self.base_frame}"
            )
        elif c == KEYCODE_E:
            self.command_frame = self.ee_frame
            self.get_logger().info(
                f"Command frame set to {self.ee_frame}"
            )

        # Quit
        elif c.upper() == KEYCODE_Q:
            return True

        # Publish messages
        if publish_twist:
            twist_msg.header.stamp = self.get_clock().now().to_msg()
            twist_msg.header.frame_id = self.command_frame
            self.twist_pub.publish(twist_msg)
        if publish_joint:
            joint_msg.header.stamp = self.get_clock().now().to_msg()
            joint_msg.header.frame_id = self.base_frame
            self.joint_pub.publish(joint_msg)

        return False

    def switch_command_type(self, cmd_type: str):
        if not self.switch_input_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().warn("ServoCommandType service not available")
            return

        req = ServoCommandType.Request()
        try:
            if cmd_type == "JOINT_JOG":
                req.command_type = ServoCommandType.Request.JOINT_JOG
            elif cmd_type == "TWIST":
                req.command_type = ServoCommandType.Request.TWIST
            elif cmd_type == "POSE":
                req.command_type = ServoCommandType.Request.POSE
            else:
                raise ValueError(f"Failed to switch input type: {cmd_type}")
        except Exception as e:
            self.get_logger().warn(f'Warning: {e}')

        future = self.switch_input_client.call_async(req)
        rclpy.spin_until_future_complete(self, future)
        if future.result() and future.result().success:
            self.get_logger().info(f"Switched to input type: {cmd_type}")
        else:
            self.get_logger().warn(f"Failed to switch input type: {cmd_type}")


def main(args=None):
    rclpy.init(args=args)
    node = KeyboardServo()

    def signal_handler(sig, frame):
        rclpy.shutdown()
        sys.exit(0)

    signal.signal(signal.SIGINT, signal_handler)
    node.run()
    rclpy.shutdown()


if __name__ == "__main__":
    main()

# ros2 run cora_moveit keyboard_servo_node
